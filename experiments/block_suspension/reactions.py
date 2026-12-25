"""Read frictionless receiver forces and check both bodies at the input clock."""

from dataclasses import dataclass
from math import dist
from typing import Any

from .motion import Sample, Vec3
from .travel import Frame


@dataclass(frozen=True)
class Reaction:
    """One candidate on a fixed receiver surface and a moving solid.

    Position is the world XYZ midpoint of the two witnesses. The unit
    normal points towards the block. Distance is negative in penetration,
    speed negative on approach. Normal force is compressive and may be zero.
    """

    surface: str
    solid: str
    position_m: Vec3
    normal: Vec3
    distance_m: float
    speed_m_s: float
    normal_n: float


def _poses(
    positions: list[Vec3], quaternions: list[tuple[float, float, float, float]]
) -> tuple[Any, Any]:
    import mujoco
    import numpy as np

    p = np.array(positions)
    if p.shape != (len(positions), 3) or not np.isfinite(p).all():
        raise ValueError("Invalid position")
    rotations = np.empty((len(p), 3, 3))
    for q, r in zip(quaternions, rotations, strict=True):
        length = np.linalg.norm(q)
        if len(q) != 4 or not abs(length - 1) < 1e-6:
            raise ValueError("Invalid orientation")
        mujoco.mju_quat2Mat(r.ravel(), np.array(q) / length)
    return p, rotations


def _reactions(
    data: Any,
    start: Sample,
    ids: dict[str, int],
    limit: int,
    line: int,
    fixed: str,
    solids: tuple[str, ...],
) -> tuple[float, tuple[Reaction, ...]]:
    """Require one taut line and only the specified frictionless pairs."""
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
    if data.xfrc_applied.any() or data.qfrc_applied.any():
        raise ValueError("Unexpected external force or torque")
    rows = set(range(data.nefc))
    tendon = [r for r in rows if data.efc_type[r] == limit and data.efc_id[r] == line]
    if len(tendon) != 1:
        raise ValueError("Expected one line limit")
    rows.remove(tendon[0])
    contacts = []
    for i, c in enumerate(data.contact):
        first, second = map(int, c.geom)
        solid = next(
            (b for b in solids if {first, second} == {ids[fixed], ids[b]}),
            None,
        )
        if solid is None or c.dim != 1:
            raise ValueError("Unexpected contact pair or dimension")
        r = int(c.efc_address)
        if (
            r not in rows
            or data.efc_type[r] != mujoco.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS
            or data.efc_id[r] != i
        ):
            raise ValueError("Lost or misidentified contact row")
        rows.remove(r)
        n = c.frame[:3] * (1 if first == ids[fixed] else -1)
        # In this eight-rate model the dense row projects the free
        # block's world translation (after the two slides) onto n.
        # Equal and opposite direction errors can cancel in the impulse.
        if data.efc_J.size != data.nefc * 8 or not (
            dist(data.efc_J.reshape(data.nefc, 8)[r, 2:5], n) < 1e-6
        ):
            raise ValueError("Contact normal disagrees with its constraint row")
        force = float(data.efc_force[r])
        if not (
            0 <= force <= 200
            and -0.001 <= c.dist <= 0
            and n[2] > 0.999
            and abs(np.linalg.norm(n) - 1) < 1e-6
            and np.isfinite(c.pos).all()
        ):
            raise ValueError("Invalid contact force, normal or point")
        velocity = start.velocity_m_s + np.cross(
            start.omega_rad_s, c.pos - start.position_m
        )
        x, y, z = map(float, c.pos)
        nx, ny, nz = map(float, n)
        contacts.append(
            Reaction(
                fixed,
                solid,
                (x, y, z),
                (nx, ny, nz),
                float(c.dist),
                float(velocity @ n),
                force,
            )
        )
    if len(contacts) != data.ncon or rows or sum(c.normal_n for c in contacts) > 200:
        raise ValueError("Unexpected native constraint or excessive contact force")
    return float(data.efc_force[tendon[0]]), tuple(contacts)


def _check_balance(
    frames: list[Frame], contacts: list[tuple[Reaction, ...]], p: Any, rotations: Any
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
