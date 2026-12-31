"""Save a 3D replay of the CPU seating, guide strike and clear descent trials."""

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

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


def render(coarse: Recording, fine: Recording) -> str:
    """Embed both checked recordings in a self-contained HTML document.

    Args:
        coarse: The 2 ms grid returned by capture.
        fine: The 1 ms grid of the same experiment.

    Returns:
        Offline replay with unrounded, ordered samples in SI units.

    Raises:
        ValueError: Mismatched grids, different geometry or non-finite data.
        OSError: Cannot read the template beside this module.
    """
    if (coarse.step_ms, fine.step_ms) != (2, 1):
        raise ValueError("Expected the 2 ms then the 1 ms grid")
    if coarse.fixed != fine.fixed or coarse.moving != fine.moving:
        raise ValueError("Expected identical geometry on both grids")
    grids = {}
    for record in (coarse, fine):
        grid = asdict(record)
        for name in ("seat", "offset", "centred"):
            grid[name]["outcome"] = getattr(record, name).outcome
        grids[record.step_ms] = grid
    data = json.dumps(grids, allow_nan=False, separators=(",", ":"))
    template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
    return template.replace("{{trials}}", data.replace("<", r"\u003c"))


def _record(refined: bool) -> Recording:
    return capture(
        seat.run("seat", refined=refined),
        strike.run("offset", refined=refined),
        strike.run("centred", refined=refined),
    )


def write(target: Path) -> None:
    """Run all six trials from reset and save an offline replay.

    Args:
        target: A new .html file in an existing directory.

    Raises:
        ValueError: Invalid extension, measurements or geometry.
        OSError: Missing directory, existing destination or file error.
        RuntimeError: Missing simulation dependency.
    """
    if target.suffix != ".html":
        raise ValueError("Choose a new .html file")
    if not target.parent.is_dir():
        raise NotADirectoryError(f"Expected an existing directory: {target.parent}")
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"Destination already exists: {target}")
    page = render(_record(False), _record(True))
    with target.open("x", encoding="utf-8") as stream:
        stream.write(page)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", type=Path, help="new .html file")
    args = parser.parse_args()
    try:
        write(args.target)
    except (ValueError, OSError) as error:
        parser.exit(1, f"{error}\n")
    print(f"Open {args.target} in a browser to replay both grids offline.")
