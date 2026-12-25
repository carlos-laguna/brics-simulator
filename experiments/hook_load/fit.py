"""Independent receiver dimensions and signed gaps at the seated sample."""

import math
from dataclasses import replace
from itertools import product

from .reference import BLOCK, BODIES, TOLERANCE, WORLD_BOUNDS, Body, Vec3

type Bounds = tuple[Vec3, Vec3]

# Absolute low and high corners in home axes (m), independent of the writer.
RECEIVER: dict[str, Bounds] = {
    "Front": ((0.060, -0.272, 0.647), (0.800, -0.252, 1.067)),
    "Rear": ((0.060, 0.252, 0.647), (0.800, 0.272, 1.067)),
    "Left": ((0.040, -0.272, 0.647), (0.060, 0.272, 1.067)),
    "Right": ((0.800, -0.272, 0.647), (0.820, 0.272, 1.067)),
    "Seat": ((0.040, -0.272, 0.627), (0.820, 0.272, 0.647)),
}
# Axis index and inward normal sign. Each gap subtracts two checked coordinates.
_FACES = {
    "Front": (1, 1),
    "Rear": (1, -1),
    "Left": (0, 1),
    "Right": (0, -1),
    "Seat": (2, 1),
}
# Guard the inclusive boundary against binary64 subtraction at metre scale.
GAP_TOLERANCE_M = 2 * TOLERANCE + 1e-15


def block_design(revision: int) -> tuple[Body, dict[str, Bounds]]:
    """Return the reference body and fresh solid bounds in the home frame.

    Args:
        revision: Integer block.lug revision, 1 or 2.

    Raises:
        ValueError: Unknown block revision.
    """
    if type(revision) is not int or revision not in (1, 2):
        raise ValueError("Expected block.lug revision 1 or 2")
    body = BODIES[BLOCK]
    solids = {
        path.split("/")[-1]: bounds
        for path, bounds in WORLD_BOUNDS.items()
        if path.startswith(BLOCK + "/")
    }
    solids["Pin"] = ((0.466, -0.055, 0.976), (0.514, 0.055, 1.024))
    if revision == 2:
        body = replace(
            body,
            size_m=(0.496, 0.720, 0.300),
            inertia_body_kg_m2=(0.6084, 0.336016, 0.764416),
        )
        # Only home Y changes. Read the end planes directly from the section.
        for name, ((x0, _, z0), (x1, _, z1)) in solids.items():
            if name == "Casting":
                front, rear = -0.248, 0.248
            elif name.startswith("Band"):
                front, rear = -0.251, 0.251
            elif name.startswith("Rivet"):
                front, rear = -0.256, -0.251
            elif name == "Plate":
                front, rear = -0.252, -0.248
            elif name.startswith("Mark"):
                front, rear = -0.254, -0.252
            else:
                continue
            solids[name] = ((x0, front, z0), (x1, rear, z1))
    return body, solids


def reference_points(name: str, bounds: Bounds) -> list[Vec3]:
    """Recover the design vertices directly from the home elevations.

    Args:
        name: Name of the r1 or r2 visual solid.
        bounds: Low and high home corners in metres.
    """
    (x0, y0, z0), (x1, y1, z1) = bounds
    if name.startswith(("Rivet", "Pin")):
        # The 32-sided end caps lie in XZ, including the four cardinal points.
        radius = (x1 - x0) / 2
        return [
            (
                (x0 + x1) / 2 + radius * math.cos(i * math.pi / 16),
                y,
                (z0 + z1) / 2 + radius * math.sin(i * math.pi / 16),
            )
            for y in (y0, y1)
            for i in range(32)
        ]
    bevel = {
        "Casting": 0.020,
        "Band0": 0.005,
        "Band1": 0.005,
        "Foot": 0.015,
        "Lug": 0.009,
    }.get(name, 0)
    corners = list(product((x0, x1), (y0, y1), (z0, z1)))
    if not bevel:
        return corners
    # Each clipped corner contributes one vertex along each incident plan edge.
    return [(x + (bevel if x == x0 else -bevel), y, z) for x, y, z in corners] + [
        (x, y + (bevel if y == y0 else -bevel), z) for x, y, z in corners
    ]


def gap_m(face: str, receiver: Bounds, solid: Bounds) -> float | None:
    """Return inward clearance in metres, negative for overlap, None for a miss.

    Args:
        face: Named guide or Seat.
        receiver: Low and high corners of its box in home axes, in metres.
        solid: Extrema of actual vertices in the same frame.

    Raises:
        ValueError: Invalid bounds, a part beyond the wall or partial coverage.
            A box cannot decide which part of a curved cap meets a short guide.
    """
    for low, high in (receiver, solid):
        if not all(
            math.isfinite(a) and math.isfinite(b) and a < b
            for a, b in zip(low, high, strict=True)
        ):
            raise ValueError(f"{face} invalid bounds")
    axis, sign = _FACES[face]
    lo, hi = receiver
    first, last = solid
    across = [i for i in range(3) if i != axis]
    if any(last[i] < lo[i] or first[i] > hi[i] for i in across):
        return None
    if any(
        first[i] < lo[i] - GAP_TOLERANCE_M or last[i] > hi[i] + GAP_TOLERANCE_M
        for i in across
    ):
        raise ValueError(f"{face} partial coverage")
    if (sign > 0 and last[axis] < lo[axis]) or (sign < 0 and first[axis] > hi[axis]):
        raise ValueError(f"Solid outside {face}")
    return first[axis] - hi[axis] if sign > 0 else lo[axis] - last[axis]


def check_fit(
    receiver: dict[str, Bounds],
    solids: dict[str, Bounds],
    proxy: Bounds,
    *,
    report_all: bool = False,
) -> str:
    """Report the limiting solid and independent proxy gap at each receiver face.

    Args:
        receiver: Measured bounds of all five boxes, keyed by name.
        solids: Measured bounds of the block meshes, keyed by name.
        proxy: Measured block proxy bounds. All inputs use home axes and metres.
        report_all: Include all five gaps in a guide failure after checking seating.

    Raises:
        ValueError: Incomplete coverage, interference or incorrect seating.
    """
    rows = []
    failed = False
    for face in RECEIVER:
        wall = receiver[face]
        gaps = {}
        for name, box in solids.items():
            value = gap_m(face, wall, box)
            if value is None:
                raise ValueError(f"{face} misses {name}")
            gaps[name] = value
        nominal = gap_m(face, wall, proxy)
        if nominal is None or not gaps:
            raise ValueError(f"{face} does not cover the seated sample")
        minimum = min(gaps.values())
        limiting = sorted(
            name for name, value in gaps.items() if value - minimum <= GAP_TOLERANCE_M
        )
        row = (
            f"{face}: {', '.join(limiting)} {minimum * 1000:+.3f} mm"
            f" (proxy {nominal * 1000:+.3f} mm)"
        )
        if face == "Seat":
            contacts = {
                name for name, value in gaps.items() if value <= GAP_TOLERANCE_M
            }
            if minimum < -GAP_TOLERANCE_M or contacts != {"Band0", "Band1"}:
                raise ValueError(f"Expected only both bands on {row}")
        elif minimum <= GAP_TOLERANCE_M:
            if not report_all:
                raise ValueError(f"Insufficient guide clearance at {row}")
            failed = True
        rows.append(row)
    report = "\n".join(rows)
    if failed:
        raise ValueError(f"Insufficient guide clearance\n{report}")
    return report
