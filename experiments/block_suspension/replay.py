"""Record complete placement trials for inspection without further simulation."""

from dataclasses import dataclass

from experiments.hook_load.fit import Bounds

from . import seat, strike
from .motion import Vec3
from .snapshots import Solid, _checked


@dataclass(frozen=True)
class Recording:
    """One grid of immutable trials and the collision solids they share.

    Fixed vertices are in world XYZ metres, moving ones in block coordinates.
    Each prism has two matching anticlockwise rings, low then high, as in
    receiver._mesh. Seat and line means are upward forces over [8, 8.5) s.
    """

    step_ms: int
    seat: seat.Trial
    offset: strike.Trial
    centred: strike.Trial
    fixed: tuple[Solid, ...]
    moving: tuple[Solid, ...]
    mean_seat_n: float
    mean_line_n: float


def _box(bounds: Bounds) -> tuple[Vec3, ...]:
    (x0, y0, z0), (x1, y1, z1) = bounds
    return tuple(
        (x, y, z) for z in (z0, z1) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    )


def capture(
    seated: seat.Trial, offset: strike.Trial, centred: strike.Trial
) -> Recording:
    """Check and retain every endpoint of three trials on a common grid.

    Args:
        seated: Partial seating at the nominal 20 ms contact setting.
        offset: Right guide strike after a 16 mm return.
        centred: Matched clear descent after the full 30 mm return.

    Returns:
        The original frozen records and copies of the unstepped model geometry.
        Contacts and line force at i act on frame i. Frame i+1 reports the
        applied input, drive effort and tension.

    Raises:
        ValueError: Inconsistent records, geometry or unexpected outcomes.
        RuntimeError: Missing optional engine for the geometry check.
    """
    summary, local, walls = _checked(seated, offset, centred)
    return Recording(
        round(seated.frames[1].block.time_s * 1000),
        seated,
        offset,
        centred,
        tuple((name, _box(bounds)) for name, bounds in walls.items()),
        tuple(
            (name, tuple((float(x), float(y), float(z)) for x, y, z in points))
            for name, points in local.items()
        ),
        summary.mean_seat_n,
        summary.mean_line_n,
    )
