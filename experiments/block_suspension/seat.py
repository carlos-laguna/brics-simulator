"""Measure how much of the driven block's weight reaches the fixed seat."""

from dataclasses import dataclass
from math import dist
from typing import Any

from .motion import Sample, Vec3
from .receiver import _inspect, _receiver
from .travel import Frame, Pair, _commands, _play


@dataclass(frozen=True)
class Contact:
    """One frictionless seat candidate at the input to a completed step.

    Position and unit normal (towards the band) use world XYZ. Negative
    distance means penetration. Speed is relative normal velocity at the
    contact point before response, negative on approach. Force is compressive.
    """

    band: str
    position_m: Vec3
    normal: Vec3
    distance_m: float
    speed_m_s: float
    normal_n: float


@dataclass(frozen=True)
class Trial:
    """Copied frames and minimum band height above the seat plane from reset.

    contacts[i] acts on frames[i] to produce frames[i+1]. The latter
    reports the command, drive force and tension for that same interval.
    line_z_n[i] is the upward line component at that input.
    """

    frames: tuple[Frame, ...]
    gap_m: tuple[float, ...]
    contacts: tuple[tuple[Contact, ...], ...]
    line_z_n: tuple[float, ...]


def _reactions(
    data: Any, start: Sample, ids: dict[str, int], limit: int, line: int
) -> tuple[float, tuple[Contact, ...]]:
    """Require one taut line and uniquely identified seat rows only."""
    import mujoco
    import numpy as np

    if any(w.number for w in data.warning) or not (
        0 <= data.ncon <= 32 and 1 <= data.nefc <= 64
    ):
        raise ValueError("Native warning or constraint capacity exceeded")
    if not (
        abs(data.ten_length[line] - start.span_m) <= 1e-6
        and dist(data.xipos[2], start.position_m) <= 1e-6
    ):
        raise ValueError("Wrong native input stage")
    rows = set(range(data.nefc))
    tendon = [r for r in rows if data.efc_type[r] == limit and data.efc_id[r] == line]
    if len(tendon) != 1:
        raise ValueError("Expected one line limit")
    rows.remove(tendon[0])
    contacts = []
    for i, c in enumerate(data.contact):
        first, second = map(int, c.geom)
        band = next(
            (b for b in ("Band0", "Band1") if {first, second} == {ids["Seat"], ids[b]}),
            None,
        )
        if band is None or c.dim != 1:
            raise ValueError("Unexpected contact pair or dimension")
        r = int(c.efc_address)
        if (
            r not in rows
            or data.efc_type[r] != mujoco.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS
            or data.efc_id[r] != i
        ):
            raise ValueError("Lost or misidentified seat row")
        rows.remove(r)
        n = c.frame[:3] * (1 if first == ids["Seat"] else -1)
        force = float(data.efc_force[r])
        if not (
            0 <= force <= 200
            and -0.001 <= c.dist <= 0
            and n[2] > 0.999
            and abs(np.linalg.norm(n) - 1) < 1e-6
            and np.isfinite(c.pos).all()
        ):
            raise ValueError("Invalid seat force, normal or point")
        # The native point is midway between the two witnesses. A swapped
        # band preserves both impulses, so check the actual bevelled footprint.
        half = n * (c.dist / 2)
        x_local, y_local, z_local = data.xmat[2].reshape(3, 3).T @ (
            c.pos + half - data.xipos[2]
        )
        u, v = abs(x_local), abs(y_local - (-0.27 if band == "Band0" else 0.27))
        if not (
            abs(c.pos[2] - half[2] - 0.147) <= 1e-5
            and abs(z_local + 0.153) <= 1e-5
            and u <= 0.24301
            and v <= 0.02601
            and u + v <= 0.26401
        ):
            raise ValueError("Contact point outside named surfaces")
        velocity = start.velocity_m_s + np.cross(
            start.omega_rad_s, c.pos - start.position_m
        )
        x, y, z = map(float, c.pos)
        nx, ny, nz = map(float, n)
        contacts.append(
            Contact(
                band,
                (x, y, z),
                (nx, ny, nz),
                float(c.dist),
                float(velocity @ n),
                force,
            )
        )
    if rows or sum(c.normal_n for c in contacts) > 200:
        raise ValueError("Unexpected native constraint or excessive seat force")
    return float(data.efc_force[tendon[0]]), tuple(contacts)


def _check_balance(
    frames: list[Frame], contacts: list[tuple[Contact, ...]], p: Any, rotations: Any
) -> tuple[float, ...]:
    """Compare each step and the integrated impulses with both bodies' motion."""
    import numpy as np

    dt = frames[1].block.time_s
    v = np.array([f.block.velocity_m_s for f in frames])
    omega = np.array([f.block.omega_rad_s for f in frames])
    if not (
        np.linalg.norm(v, axis=1).max() < 0.4
        and np.linalg.norm(omega, axis=1).max() < 1
    ):
        raise ValueError("Block outside motion envelope")
    support_v = np.array([f.velocity_m_s for f in frames])
    drive = np.array([f.effort_n for f in frames[1:]], dtype=float)
    arm = rotations[:-1, :, 2] * 0.2
    line = np.array([f.support_m for f in frames[:-1]]) - p[:-1] - arm
    tension = np.array([f.block.tension_n for f in frames[1:]], dtype=float)
    pull = line * (tension / np.linalg.norm(line, axis=1))[:, None]
    force = np.zeros_like(pull)
    moment = np.cross(arm, pull)
    for i, rows in enumerate(contacts):
        if rows:
            reactions = np.array([c.normal for c in rows]) * np.array(
                [[c.normal_n] for c in rows]
            )
            offsets = np.array([c.position_m for c in rows]) - p[i]
            force[i] = reactions.sum(axis=0)
            moment[i] += np.cross(offsets, reactions).sum(axis=0)
    inertia = (
        rotations @ np.diag([0.6084, 0.3204, 0.7488]) @ rotations.transpose(0, 2, 1)
    )
    angular = np.einsum("nij,nj->ni", inertia, omega)
    # The slides constrain Y. The pin is at the support COM.
    for momentum, rate, local, total in (
        (12 * v, pull + force - [0, 0, 117.72], 24e-6, 0.0012),
        (12 * support_v[:, ::2], drive - pull[:, ::2] - [0, 117.72], 24e-6, 0.0012),
        (angular, moment, 2e-6, 0.0001),
    ):
        residual = np.diff(momentum, axis=0) - dt * rate
        if not (
            np.max(abs(residual)) < local and np.max(abs(residual.sum(axis=0))) < total
        ):
            raise ValueError("Impulse disagrees with momentum")
    return tuple(map(float, pull[:, 2]))


def _gaps(local: dict[str, Any], p: Any, rotations: Any, top: float) -> Any:
    """Require full plan coverage on entry, including omitted visual details."""
    import numpy as np

    from experiments.hook_load.fit import block_design, reference_points

    _, drawing = block_design(1)
    gap = np.full(len(p), np.inf)
    for name, box in drawing.items():
        vertices = local.get(name)
        if vertices is None:
            home = np.array(reference_points(name, box)) - [0.43, 0, 0.8]
            vertices = home[:, [1, 0, 2]] * [1, -1, 1]
        world = rotations @ vertices.T + p[:, :, None]
        bottom = world[:, 2].min(axis=1) - top
        # Inside the rim every vertex must lie within the full opening.
        entering = bottom <= 0.42001
        if np.any(
            abs(world[entering, :2] - np.array([[0.43], [0]]))
            >= np.array([[0.36999], [0.25199]])
        ):
            raise ValueError(f"Insufficient guide clearance for {name}")
        if name.startswith("Band"):
            gap = np.minimum(gap, bottom)
        elif bottom.min() <= 1e-5:
            raise ValueError(f"Unexpected seat approach by {name}")
    if gap.min() < -0.001:
        raise ValueError("Excessive band penetration")
    return gap


def _measure(
    frames: list[Frame],
    local: dict[str, Any],
    top: float,
    contacts: list[tuple[Contact, ...]],
) -> Trial:
    """Reconstruct endpoint gaps from compiled vertices, independent of candidates."""
    import mujoco
    import numpy as np

    rotations = np.empty((len(frames), 3, 3))
    for frame, r in zip(frames, rotations, strict=True):
        q = np.array(frame.block.rotation_wxyz)
        length = np.linalg.norm(q)
        if not abs(length - 1) < 1e-6:
            raise ValueError("Invalid orientation")
        mujoco.mju_quat2Mat(r.ravel(), q / length)
    p = np.array([f.block.position_m for f in frames])
    gap = _gaps(local, p, rotations, top)
    line_z = _check_balance(frames, contacts, p, rotations)
    for g, rows in zip(gap[:-1], contacts, strict=True):
        if (rows and abs(g - min(c.distance_m for c in rows)) > 1e-5) or (
            not rows and g < -1e-5
        ):
            raise ValueError("Contact depth disagrees with input gap")
    return Trial(tuple(frames), tuple(map(float, gap)), tuple(contacts), line_z)


def _simulate(commands: list[Pair], refined: bool, tau_s: float) -> Trial:
    model, solver = _receiver(tau_s)
    m = solver.mj_model
    ids, local = _inspect(m, tau_s)
    contacts = []

    def observe(data: Any, start: Sample, limit: int, line: int) -> float:
        tension, points = _reactions(data, start, ids, limit, line)
        contacts.append(points)
        return tension

    frames = _play(model, solver, commands, refined, observe)
    seat = ids["Seat"]
    return _measure(
        frames, local, float(m.geom_pos[seat, 2] + m.geom_size[seat, 2]), contacts
    )


def run(case: str, *, refined: bool = False) -> Trial:
    """Lower the free block into the receiver from reset on CPU.

    Args:
        case: "stop" for the original approach and zero request.
        refined: Halve the 2 ms solver step at fixed command timing.

    Raises:
        ValueError: Unknown case or invalid evidence.
        TypeError: Non-boolean grid flag.
        RuntimeError: Missing optional engine.
    """
    if not isinstance(case, str) or case != "stop":
        raise ValueError("Expected stop")
    if not isinstance(refined, bool):
        raise TypeError("Expected a boolean refined flag")
    return _simulate(_commands("travel"), refined, 0.020)
