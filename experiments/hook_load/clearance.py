"""Measure signed gaps over the finite height of a receiver guide."""

import math
from collections.abc import Iterable

from .fit import GAP_TOLERANCE_M, RECEIVER, Bounds, gap_m
from .reference import Vec3

type Edges = list[tuple[Vec3, Vec3]]


def bounds(points: Iterable[Vec3]) -> Bounds:
    """Return home extrema of finite vertices in metres."""
    axes = list(zip(*points, strict=True))
    if len(axes) != 3 or not all(math.isfinite(v) for axis in axes for v in axis):
        raise ValueError("Expected finite 3D vertices")
    return tuple(map(min, axes)), tuple(map(max, axes))


def approach_gap_m(face: str, wall: Bounds, edges: Edges) -> float | None:
    """Measure one solid at the seat or within a guide's vertical span.

    Args:
        face: Receiver face name.
        wall: Measured low and high corners of its axis-aligned box, home m.
        edges: All edges of a verified convex polyhedron in the same frame.

    Returns:
        Signed inward normal gap in metres, or None for no coverage.

    Raises:
        ValueError: Invalid geometry, partial horizontal coverage or unresolved
            vertical engagement. The seat requires full plan coverage.
    """
    if face not in RECEIVER or any(
        not math.isfinite(a) or not math.isfinite(b) or a >= b
        for a, b in zip(*wall, strict=True)
    ):
        raise ValueError(f"Invalid receiver face {face}")
    points = [point for edge in edges for point in edge]
    solid = bounds(points)
    # A near miss in width cannot be rounded into full coverage. A tip
    # just outside the guide could otherwise reverse the reported sign.
    across = {"Front": (0,), "Rear": (0,), "Left": (1,), "Right": (1,), "Seat": (0, 1)}
    for i in across[face]:
        if solid[1][i] < wall[0][i] or solid[0][i] > wall[1][i]:
            return None
        if solid[0][i] < wall[0][i] or solid[1][i] > wall[1][i]:
            raise ValueError(f"{face} partial coverage")
    if face == "Seat":
        return gap_m(face, wall, solid)
    bottom, top = wall[0][2], wall[1][2]
    depth = min(top, solid[1][2]) - max(bottom, solid[0][2])
    if depth < -GAP_TOLERANCE_M:
        return None
    if depth <= GAP_TOLERANCE_M:
        raise ValueError(f"{face} unresolved vertical coverage")

    # The two cuts are parallel. Every vertex of the clipped solid is
    # either an original vertex or an edge crossing one of the cuts.
    clipped = [p for p in points if bottom <= p[2] <= top]
    for a, b in edges:
        for z in (bottom, top):
            if min(a[2], b[2]) < z < max(a[2], b[2]):
                t = (z - a[2]) / (b[2] - a[2])
                clipped.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), z))
    return gap_m(face, wall, bounds(clipped))


def gap_state(value_m: float) -> str:
    """Classify an unrounded normal gap in metres within the difference budget."""
    if not math.isfinite(value_m):
        raise ValueError("Expected a finite gap")
    if abs(value_m) <= GAP_TOLERANCE_M:
        return "touch"
    return "overlap" if value_m < 0 else "clear"
