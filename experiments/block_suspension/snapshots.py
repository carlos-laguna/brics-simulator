"""Select measured inputs and their completed steps for a placement comparison."""

from dataclasses import dataclass
from itertools import product
from math import dist
from statistics import fmean
from typing import Any

from experiments.hook_load.fit import RECEIVER, Bounds

from . import seat, strike
from .motion import Vec3, _check_suspension
from .reactions import Reaction, _poses
from .receiver import _inspect, _receiver
from .travel import Frame, Pair

type Solid = tuple[str, tuple[Vec3, ...]]


@dataclass(frozen=True)
class Snapshot:
    """One input pose and its report, sharing immutable frames with the trial.

    Contacts and upward line force act at start. The end frame reports
    tension and drive readings. Gap is vertical over the named surface,
    except for the centred control's horizontal clearance to the right.
    The eye and convex vertices are copied in world XYZ metres.
    """

    start: Frame
    end: Frame
    contacts: tuple[Reaction, ...]
    line_z_n: float
    gap_m: float
    eye_m: Vec3
    solids: tuple[Solid, ...]


@dataclass(frozen=True)
class Comparison:
    """First loads, neighbouring inputs and final half-second upward means."""

    before_seat: Snapshot
    seat: Snapshot
    supported: Snapshot
    before_strike: Snapshot
    strike: Snapshot
    unloaded: Snapshot
    separated: Snapshot
    clear: Snapshot
    mean_seat_n: float
    mean_line_n: float


def _bands(rows: tuple[seat.Contact, ...]) -> tuple[Reaction, ...]:
    return tuple(
        Reaction(
            "Seat",
            c.band,
            c.position_m,
            c.normal,
            c.distance_m,
            c.speed_m_s,
            c.normal_n,
        )
        for c in rows
    )


def _check(
    trial: seat.Trial | strike.Trial,
    dt: float,
    commands: list[Pair],
    local: dict[str, Any],
    walls: dict[str, Bounds],
) -> None:
    """Recheck the joined records before selecting even one pose."""
    import numpy as np

    frames = trial.frames
    stride = round(0.002 / dt)
    count = 4250 * stride
    if len(frames) != count + 1 or len(trial.contacts) != count:
        raise ValueError("Expected the same complete 8.5 s grid")
    reset = frames[0]
    if (reset.input_m_s, reset.effort_n, reset.block.tension_n) != (None, None, None):
        raise ValueError("Unexpected report at reset")
    if any(f.block.time_s != i * dt for i, f in enumerate(frames)):
        raise ValueError("Wrong frame time")
    for i, end in enumerate(frames[1:]):
        if (
            end.input_m_s is None
            or not dist(end.input_m_s, commands[i // stride]) <= 2e-8
            or end.effort_n is None
            or end.block.tension_n is None
            or not 0 < end.block.tension_n < 200
        ):
            raise ValueError("Missing or mismatched step report")

    p, rotations = _poses(
        [f.block.position_m for f in frames], [f.block.rotation_wxyz for f in frames]
    )
    pin = np.array([f.support_m for f in frames])
    # Translating both pins preserves span. Check each absolute reset and
    # Euler displacement, allowing 0.5 µm for rounded float32 endpoints.
    for positions, initial, velocities in (
        (pin, (0.43, 0, 1.75), [f.velocity_m_s for f in frames[1:]]),
        (p, (0.43, 0, 0.7996), [f.block.velocity_m_s for f in frames[1:]]),
    ):
        if not (
            dist(positions[0], initial) < 1e-6
            and np.max(abs(np.diff(positions, axis=0) - dt * np.array(velocities)))
            < 5e-7
        ):
            raise ValueError("Inconsistent reset or step position")
    spans = np.linalg.norm(pin - p - 0.2 * rotations[:, :, 2], axis=1)
    if not np.allclose(spans, [f.block.span_m for f in frames], rtol=0, atol=1e-6):
        raise ValueError("Inconsistent pin span")
    # The native readers check the solver rows. Reuse their geometric and
    # impulse checks here so an edited record cannot borrow another pose.
    if isinstance(trial, seat.Trial):
        contacts = [_bands(row) for row in trial.contacts]
        for i, row in enumerate(contacts):
            if row:
                seat._check_bands(row, p[i], rotations[i])
        measured: seat.Trial | strike.Trial = seat._measure(
            list(frames), local, walls["Seat"][1][2], contacts
        )
        pairs = {("Seat", "Band0"), ("Seat", "Band1")}
    else:
        contacts = list(trial.contacts)
        measured = strike._measure(list(frames), local, walls["Right"], contacts)
        pairs = {("Right", "Casting")}
    if measured != trial:
        raise ValueError("Inconsistent clearance or line force")
    for i, row in enumerate(contacts):
        if len({c.position_m for c in row}) != len(row):
            raise ValueError("Duplicate reaction point")
        for c in row:
            if not (
                (c.surface, c.solid) in pairs
                and 0 <= c.normal_n <= 200
                and -0.001 <= c.distance_m <= 0
                and dist(c.normal, rotations[i, :, 2]) < 1e-6
            ):
                raise ValueError("Invalid pair, reaction or underside normal")
            # In these runs the witnesses lie on bevels. Sliding both points
            # inwards can preserve the total force and moment.
            arm = c.position_m - p[i]
            a, b, _ = rotations[i].T @ (arm + np.array(c.normal) * c.distance_m / 2)
            centre, limit = {
                "Casting": (0, 0.580),
                "Band0": (-0.270, 0.264),
                "Band1": (0.270, 0.264),
            }[c.solid]
            if not abs(abs(a) + abs(b - centre) - limit) <= 1e-5:
                raise ValueError("Witness off the bevel")
            block = frames[i].block
            speed = np.dot(c.normal, block.velocity_m_s) + np.dot(
                np.cross(arm, c.normal), block.omega_rad_s
            )
            if not abs(c.speed_m_s - speed) < 1e-9:
                raise ValueError("Inconsistent contact speed")


def _snapshot(
    trial: seat.Trial | strike.Trial,
    i: int,
    local: dict[str, Any],
    walls: dict[str, Bounds],
) -> Snapshot:
    if isinstance(trial, seat.Trial):
        contacts = _bands(trial.contacts[i])
        gap = trial.gap_m[i]
    else:
        contacts = trial.contacts[i]
        clearance = trial.clearances[i]
        gap = -clearance.overlap_m if clearance.gap_m is None else clearance.gap_m
    block = trial.frames[i].block
    p, r = _poses([block.position_m], [block.rotation_wxyz])
    eye = p[0] + 0.2 * r[0, :, 2]
    solids: list[Solid] = [
        (name, tuple(product((x0, x1), (y0, y1), (z0, z1))))
        for name, ((x0, y0, z0), (x1, y1, z1)) in walls.items()
    ]
    for name, vertices in local.items():
        world = vertices @ r[0].T + p[0]
        solids.append(
            (name, tuple((float(x), float(y), float(z)) for x, y, z in world))
        )
    return Snapshot(
        trial.frames[i],
        trial.frames[i + 1],
        contacts,
        trial.line_z_n[i],
        gap,
        (float(eye[0]), float(eye[1]), float(eye[2])),
        tuple(solids),
    )


def compare(
    seated: seat.Trial, offset: strike.Trial, centred: strike.Trial
) -> Comparison:
    """Select actual frames from three complete CPU records without stepping.

    Args:
        seated: The sustained seat trial.
        offset: The guide strike after a 16 mm return.
        centred: The matched clear descent after a 30 mm return.

    Returns:
        Immutable snapshots with copied world geometry and shared frames.

    Raises:
        ValueError: Inconsistent records, geometry or unexpected outcomes.
        RuntimeError: Missing optional engine for the unstepped geometry check.
    """
    summary, _, _ = _checked(seated, offset, centred)
    return summary


def _checked(
    seated: seat.Trial, offset: strike.Trial, centred: strike.Trial
) -> tuple[Comparison, dict[str, Any], dict[str, Bounds]]:
    """Share the drawing's checks and untransformed solids with full replay."""
    if len(seated.frames) < 2 or seated.frames[1].block.time_s not in (0.001, 0.002):
        raise ValueError("Expected a 1 or 2 ms step")
    dt = seated.frames[1].block.time_s
    # Recover the same checked vertices without touching a running world.
    _, solver = _receiver(0.020)
    m = solver.mj_model
    ids, local = _inspect(m, 0.020)
    _check_suspension(m, 2, 1, (0, 0, 0))
    walls: dict[str, Bounds] = {
        name: (
            tuple(m.geom_pos[g] - m.geom_size[g]),
            tuple(m.geom_pos[g] + m.geom_size[g]),
        )
        for name, g in ids.items()
        if name in RECEIVER
    }
    _check(seated, dt, seat._descent("seat"), local, walls)
    _check(offset, dt, strike._approach(0.014), local, walls)
    _check(centred, dt, strike._approach(0), local, walls)

    def sample(trial: seat.Trial | strike.Trial, i: int) -> Snapshot:
        return _snapshot(trial, i, local, walls)

    if (seated.outcome, offset.outcome, centred.outcome) != (
        "partial",
        "strike",
        "clear",
    ):
        raise ValueError("Expected partial seating, a strike and a clear descent")
    tail = round(0.5 / dt)
    first = next(i for i, load in enumerate(seated.seat_z_n) if load > 0)
    loads = offset.normal_n
    hit = next(i for i, load in enumerate(loads) if load > 0)
    last = max(i for i, rows in enumerate(offset.contacts) if rows)
    low = min(
        range(len(centred.contacts)), key=lambda i: centred.clearances[i].bottom_m
    )
    # Losing an unloaded point leaves all force balances unchanged.
    final_y = sorted(c.position_m[1] for c in offset.contacts[last])
    if len(final_y) != 2 or not final_y[0] < 0 < final_y[1]:
        raise ValueError("Expected the final candidate on both bevels")
    # These are the particular events labelled in the drawing. A different
    # contact sequence needs its own interpretation.
    if (
        first == 0
        or seated.contacts[first - 1]
        or offset.contacts[hit - 1]
        or {c.band for c in seated.contacts[first] if c.normal_n > 0} != {"Band1"}
        or any(
            abs(c.position_m[0] - c.normal[0] * c.distance_m / 2 - walls["Right"][0][0])
            > 1e-5
            for c in offset.contacts[hit]
        )
        or loads[last]
        or not any(loads[i - 1] == 0 < loads[i] for i in range(hit + 1, last))
    ):
        raise ValueError(
            "Expected Band1, an intermittent edge strike and an unloaded candidate"
        )
    summary = Comparison(
        sample(seated, first - 1),
        sample(seated, first),
        sample(seated, len(seated.contacts) - 1),
        sample(offset, hit - 1),
        sample(offset, hit),
        sample(offset, last),
        sample(offset, len(offset.contacts) - 1),
        sample(centred, low),
        fmean(seated.seat_z_n[-tail:]),
        fmean(seated.line_z_n[-tail:]),
    )
    return summary, local, walls
