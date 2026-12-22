"""Measure the vertical section at home X = 0.700 m."""

import math
from collections.abc import Iterable
from dataclasses import dataclass

from .reference import Vec3

X_M = 0.700


@dataclass(frozen=True)
class Rectangle:
    """Limits of a rectangular cut in the home YZ plane, in metres."""

    front_m: float
    rear_m: float
    bottom_m: float
    top_m: float


def cut(edges_m: Iterable[tuple[Vec3, Vec3]]) -> Rectangle | None:
    """Return the section limits of one solid, or None for a miss.

    Args:
        edges_m: Edges of a checked convex solid in home metres. Each pair
            gives two XYZ endpoints. Shared edges may occur more than once.

    Raises:
        ValueError: Non-finite coordinates or intersection.
    """
    points = []
    for a, b in edges_m:
        if not all(math.isfinite(v) for v in (*a, *b)):
            raise ValueError("Non-finite edge")
        # Keep exact endpoints, including both ends of a coplanar edge.
        # A nearby vertex must still be interpolated on the crossing edge.
        for x, y, z in (a, b):
            if x == X_M:
                points.append((y, z))
        if a[0] > b[0]:
            a, b = b, a
        if a[0] < X_M < b[0]:
            span = b[0] - a[0]
            t = (X_M - a[0]) / span
            y = a[1] + t * (b[1] - a[1])
            z = a[2] + t * (b[2] - a[2])
            if not all(map(math.isfinite, (span, y, z))):
                raise ValueError("Non-finite intersection")
            points.append((y, z))
    if not points:
        return None
    ys, zs = zip(*points)
    return Rectangle(min(ys), max(ys), min(zs), max(zs))
