"""Small copied-geometry queries for the box/tray placement evaluator.

Positive values are Euclidean separation. Negative values are the minimum rigid
translation to separate the two convex sets (orientations held fixed). These are
geometric queries only; they neither resolve contact nor access a simulator.
"""

from dataclasses import dataclass
from itertools import pairwise, product
from math import isfinite, sqrt

from brics._validation import _real_float

Vector = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]
_AXES: tuple[Vector, ...] = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
_SIGNS = tuple(product((-1, 1), repeat=3))
_EDGES = tuple(
    (i, j) for i in range(8) for j in range(i + 1, 8) if (i ^ j) in (1, 2, 4)
)


def _add(a: Vector, b: Vector) -> Vector:
    return a[0] + b[0], a[1] + b[1], a[2] + b[2]


def _sub(a: Vector, b: Vector) -> Vector:
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def _scale(a: Vector, s: float) -> Vector:
    return a[0] * s, a[1] * s, a[2] * s


def _dot(a: Vector, b: Vector) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vector, b: Vector) -> Vector:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm(a: Vector) -> float:
    return sqrt(_dot(a, a))


def _tuple(values: tuple[float, ...], count: int, name: str) -> tuple[float, ...]:
    if not isinstance(values, tuple) or len(values) != count:
        raise TypeError(f"{name} must be a {count}-component tuple")
    converted = tuple(_real_float(v, name) for v in values)
    if not all(isfinite(v) and abs(v) <= 1e6 for v in converted):
        raise ValueError(f"{name} must be finite and within the geometry range")
    return converted


@dataclass(frozen=True, slots=True)
class BoxGeometry:
    """Copied closed oriented box, with SI lengths and a local-to-world rotation.

    Attributes:
        centre_world_m: World XYZ centre, each coordinate within +/-1e6 m.
        half_extents_m: Strictly positive local XYZ half extents, at most 1e6 m.
        rotation_world_wxyz: Scalar-first quaternion. Norm error up to 1e-5 is
            normalised in this copy; larger errors fail. Sign is immaterial.

    The broad arithmetic range is not a supported physical scene envelope.
    """

    centre_world_m: Vector = (0.0, 0.0, 0.0)
    half_extents_m: Vector = (1.0, 1.0, 1.0)
    rotation_world_wxyz: Quaternion = (1.0, 0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        for name in ("centre_world_m", "half_extents_m", "rotation_world_wxyz"):
            values = _tuple(
                getattr(self, name), 4 if name.startswith("rotation") else 3, name
            )
            if name == "half_extents_m" and min(values) <= 0:
                raise ValueError("half_extents_m must be positive")
            if name.startswith("rotation"):
                norm = sqrt(sum(v * v for v in values))
                if abs(norm - 1) > 1e-5:
                    raise ValueError("rotation_world_wxyz must be a unit quaternion")
                values = tuple(v / norm for v in values)
            object.__setattr__(self, name, values)

    @property
    def axes(self) -> tuple[Vector, Vector, Vector]:
        """Local X/Y/Z unit axes expressed in world XYZ."""
        w, x, y, z = self.rotation_world_wxyz
        return (
            (1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)),
            (2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)),
            (2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)),
        )

    def world(self, local: Vector) -> Vector:
        """Transform a local XYZ point in metres to world coordinates."""
        axes = self.axes
        return _add(
            self.centre_world_m,
            _add(
                _add(_scale(axes[0], local[0]), _scale(axes[1], local[1])),
                _scale(axes[2], local[2]),
            ),
        )

    def local(self, world: Vector) -> Vector:
        """Transform a world XYZ point in metres to local coordinates."""
        v = _sub(world, self.centre_world_m)
        a, b, c = self.axes
        return _dot(v, a), _dot(v, b), _dot(v, c)

    @property
    def vertices_world_m(self) -> tuple[Vector, ...]:
        """All eight corners, in deterministic local sign order."""
        x, y, z = self.half_extents_m
        return tuple(self.world((i * x, j * y, k * z)) for i, j, k in _SIGNS)


@dataclass(frozen=True, slots=True)
class GeometryQuery:
    """Signed separation/translation depth, with no contact-force interpretation.

    Units are metres, vectors world XYZ. Positive separation has closest points on
    A and B and a unit normal from B to A. At overlap, witnesses are unavailable;
    the normal is a minimum-translation direction for A. At touching, the normal
    uses the first tied facet. Symmetric ties are deterministic, not unique physics.
    """

    signed_distance_m: float
    point_a_world_m: Vector | None
    point_b_world_m: Vector | None
    normal_b_to_a_world: Vector


def _projection_radius(box: BoxGeometry, axis: Vector) -> float:
    return sum(h * abs(_dot(a, axis)) for h, a in zip(box.half_extents_m, box.axes))


def _closest(point: Vector, box: BoxGeometry) -> Vector:
    x, y, z = box.local(point)
    a, b, c = box.half_extents_m
    return box.world((max(-a, min(a, x)), max(-b, min(b, y)), max(-c, min(c, z))))


def _segment_pair(p: Vector, q: Vector, r: Vector, s: Vector) -> tuple[Vector, Vector]:
    # Constrained quadratic on [0,1]^2: interior stationary point or an edge.
    u, v, w = _sub(q, p), _sub(s, r), _sub(p, r)
    a, b, c, d, e = _dot(u, u), _dot(u, v), _dot(v, v), _dot(u, w), _dot(v, w)
    candidates = [
        (0.0, max(0.0, min(1.0, e / c))),
        (1.0, max(0.0, min(1.0, (e + b) / c))),
        (max(0.0, min(1.0, -d / a)), 0.0),
        (max(0.0, min(1.0, (b - d) / a)), 1.0),
    ]
    # Cross products retain the small angle between nearly parallel edges;
    # a*c-b*b can cancel to zero and discard their interior closest pair.
    normal = _cross(u, v)
    det = _dot(normal, normal)
    if det > 0:
        t = _dot(_cross(v, w), normal) / det
        f = _dot(_cross(u, w), normal) / det
        if 0 <= t <= 1 and 0 <= f <= 1:
            candidates.append((t, f))
    points = [(_add(p, _scale(u, t)), _add(r, _scale(v, f))) for t, f in candidates]
    return min(points, key=lambda pair: _dot(_sub(*pair), _sub(*pair)))


def _unit_axes(axes: list[Vector]) -> list[Vector]:
    # Exactly parallel products vanish. Tiny non-zero products are still retained;
    # dropping them with a geometric tolerance could hide a separating facet.
    return [_scale(a, 1 / n) for a in axes if (n := _norm(a)) > 0]


def box_distance(a: BoxGeometry, b: BoxGeometry) -> GeometryQuery:
    """Query two closed boxes, using exact convex features in float64 arithmetic.

    Args:
        a: First copied box; positive normal points towards it.
        b: Second copied box, commonly a fixture or zone.

    Disjoint minima occur at vertex/face or edge/edge features. For overlap the
    box Minkowski difference has face normals from the two boxes and edge cross
    products; the nearest supporting plane gives minimum translation depth,
    including containment. No SAT positive gap is returned as Euclidean distance.
    """
    aa, bb = a.axes, b.axes
    delta = _sub(a.centre_world_m, b.centre_world_m)
    axes = _unit_axes([*aa, *bb, *(_cross(u, v) for u in aa for v in bb)])
    axis = max(
        axes,
        key=lambda n: (
            abs(_dot(delta, n)) - _projection_radius(a, n) - _projection_radius(b, n)
        ),
    )
    gap = (
        abs(_dot(delta, axis))
        - _projection_radius(a, axis)
        - _projection_radius(b, axis)
    )
    normal = _scale(axis, 1 if _dot(delta, axis) >= 0 else -1)
    if gap <= 0:
        return GeometryQuery(gap, None, None, normal)
    av, bv = a.vertices_world_m, b.vertices_world_m
    candidates = [(p, _closest(p, b)) for p in av] + [(_closest(p, a), p) for p in bv]
    candidates.extend(
        _segment_pair(av[i], av[j], bv[k], bv[l]) for i, j in _EDGES for k, l in _EDGES
    )
    p, q = min(candidates, key=lambda pair: _dot(_sub(*pair), _sub(*pair)))
    d = _norm(_sub(p, q))
    if not isfinite(d) or d <= 0:
        raise ValueError("Inconsistent separated box geometry")
    return GeometryQuery(d, p, q, _scale(_sub(p, q), 1 / d))


def capsule_distance(
    start: Vector, end: Vector, radius_m: float, box: BoxGeometry
) -> GeometryQuery:
    """Query the complete closed capsule, including both hemispherical end caps.

    Args:
        start: First moving endpoint in world metres.
        end: Second moving endpoint in world metres; may coincide with start.
        radius_m: Non-negative measurement radius in metres, at most 1e6.
        box: Copied obstacle/zone geometry.

    Segment-to-box separation minimises a piecewise quadratic in segment parameter.
    Overlap uses the segment/box Minkowski zonotope's facets. Offsetting that convex
    set by a ball subtracts the radius from its signed distance. This also handles
    a point segment, containment and a centreline intersecting the box.
    """
    _tuple(start, 3, "start")
    _tuple(end, 3, "end")
    radius_m = _real_float(radius_m, "radius_m")
    if not isfinite(radius_m) or not 0 <= radius_m <= 1e6:
        raise ValueError("radius_m must be finite and non-negative")
    p, q = box.local(start), box.local(end)
    u = _sub(q, p)
    cuts = {0.0, 1.0}
    for x, v, h in zip(p, u, box.half_extents_m):
        if v:
            cuts.update(t for sign in (-1, 1) if 0 < (t := (sign * h - x) / v) < 1)
    times = sorted(cuts)
    candidates = list(times)
    for lo, hi in pairwise(times):
        mid = (lo + hi) / 2
        numerator = denominator = 0.0
        for x, v, h in zip(p, u, box.half_extents_m):
            at = x + v * mid
            if abs(at) > h:
                target = h if at > 0 else -h
                numerator += v * (x - target)
                denominator += v * v
        if denominator:
            candidates.append(max(lo, min(hi, -numerator / denominator)))
    pairs = []
    for t in candidates:
        point = _add(start, _scale(_sub(end, start), t))
        pairs.append((point, _closest(point, box)))
    first, second = min(pairs, key=lambda pair: _dot(_sub(*pair), _sub(*pair)))
    distance = _norm(_sub(first, second))
    if distance > 1e-14:
        normal = _scale(_sub(first, second), 1 / distance)
        signed = distance - radius_m
        return GeometryQuery(
            signed,
            _sub(first, _scale(normal, radius_m)) if signed > 0 else None,
            second if signed > 0 else None,
            normal,
        )
    direction = _sub(end, start)
    centre = _scale(_add(start, end), 0.5)
    delta = _sub(centre, box.centre_world_m)
    axes = _unit_axes([*box.axes, *(_cross(direction, a) for a in box.axes)])
    axis = max(
        axes,
        key=lambda n: (
            abs(_dot(delta, n))
            - 0.5 * abs(_dot(direction, n))
            - _projection_radius(box, n)
        ),
    )
    gap = (
        abs(_dot(delta, axis))
        - 0.5 * abs(_dot(direction, axis))
        - _projection_radius(box, axis)
        - radius_m
    )
    return GeometryQuery(
        gap, None, None, _scale(axis, 1 if _dot(delta, axis) >= 0 else -1)
    )
