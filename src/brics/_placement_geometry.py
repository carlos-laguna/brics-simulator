"""Small copied-geometry queries for the box/tray placement evaluator.

Positive values are Euclidean separation. Negative values are the minimum rigid
translation to separate the two convex sets (orientations held fixed). These are
geometric queries only; they neither resolve contact nor access a simulator.
"""

from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from itertools import combinations, pairwise, product
from math import hypot, isfinite, isqrt, lcm, sqrt

from brics._validation import _real_float

Vector = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]
type _Triple[T] = tuple[T, T, T]
_SIGNS = tuple(product((-1, 1), repeat=3))


def _add[T: (int, float)](a: _Triple[T], b: _Triple[T]) -> _Triple[T]:
    return a[0] + b[0], a[1] + b[1], a[2] + b[2]


def _sub[T: (int, float)](a: _Triple[T], b: _Triple[T]) -> _Triple[T]:
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def _scale[T: (int, float)](a: _Triple[T], s: T) -> _Triple[T]:
    return a[0] * s, a[1] * s, a[2] * s


def _dot[T: (int, float)](a: _Triple[T], b: _Triple[T]) -> T:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross[T: (int, float)](a: _Triple[T], b: _Triple[T]) -> _Triple[T]:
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

    Units are metres, vectors world XYZ. Positive separation has rounded closest
    points on A and B and a unit normal from B to A. The points can round to the
    same coordinates. The normal uses the original separation vector. Touch and
    overlap have no point witnesses. Their normal gives a supporting direction
    for translating A, with deterministic selection among tied facets.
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


def _unit_axes(axes: list[Vector]) -> list[Vector]:
    # Exactly parallel products vanish. Tiny non-zero products are still retained;
    # dropping them with a geometric tolerance could hide a separating facet.
    return [_scale(a, 1 / n) for a in axes if (n := _norm(a)) > 0]


# In a common length unit each box is c + sum(t_i * g_i), -1 <= t_i <= 1.
# The three generators are its rotated half-edges. Keep the denominator implicit
# in all feature tests, including the projections of almost parallel edges.
_IntVector = tuple[int, int, int]


def _integers(values: tuple[float, ...]) -> tuple[tuple[int, ...], int]:
    """Put binary64 values over one denominator (all are powers of two)."""
    ratios = [v.as_integer_ratio() for v in values]
    scale = max(d for _, d in ratios)
    return tuple(n * (scale // d) for n, d in ratios), scale


@dataclass(frozen=True, slots=True)
class _Shape:
    centre: _IntVector
    generators: tuple[_IntVector, ...]
    scale: int

    def rescale(self, scale: int) -> "_Shape":
        if self.scale == scale:
            return self
        factor = scale // self.scale
        return _Shape(
            _scale(self.centre, factor),
            tuple(_scale(g, factor) for g in self.generators),
            scale,
        )


def _box(box: BoxGeometry) -> _Shape:
    # The stored quaternion may still differ slightly from unit length.
    # R(q) = R(q/|q|) uses only products divided by q.q, no rounded square root.
    (w, x, y, z), _ = _integers(box.rotation_world_wxyz)
    n = w * w + x * x + y * y + z * z
    (cx, cy, cz, hx, hy, hz), scale = _integers(
        (*box.centre_world_m, *box.half_extents_m)
    )
    return _Shape(
        _scale((cx, cy, cz), n),
        (
            _scale(
                (n - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)), hx
            ),
            _scale(
                (2 * (x * y - z * w), n - 2 * (x * x + z * z), 2 * (y * z + x * w)), hy
            ),
            _scale(
                (2 * (x * z + y * w), 2 * (y * z - x * w), n - 2 * (x * x + y * y)), hz
            ),
        ),
        scale * n,
    )


def _unit(v: _IntVector) -> Vector:
    # Scale before conversion. Neither enormous integers nor subnormal lengths
    # should overflow a reciprocal or lose a direction on squaring.
    largest = max(map(abs, v))
    x, y, z = (a / largest for a in v)
    length = hypot(x, y, z)
    return x / length, y / length, z / length


_MIDPOINT_BITS = 1075  # Half the least positive binary64 subnormal is 2**-1075.


def _root(square: int, denominator: int) -> float:
    """Round sqrt(square)/denominator to binary64 without squaring in float."""
    # Every binary64 rounding midpoint is a multiple of 2**-1075. Keep an
    # exact grid hit, otherwise use the centre of its open grid cell. Both
    # give the same nearest-even rounding as the original square root.
    scaled = square << (2 * _MIDPOINT_BITS)
    floor = isqrt(scaled) // denominator
    remainder = (floor * denominator) ** 2 != scaled
    result = (2 * floor + remainder) / (1 << (_MIDPOINT_BITS + 1))
    if result == 0 and square:
        raise ValueError("Non-zero geometry distance below binary64 resolution")
    return result


def _point(point: _IntVector, denominator: int) -> Vector:
    x, y, z = point
    return x / denominator, y / denominator, z / denominator


def _projections(
    w: _IntVector, u: _IntVector, v: _IntVector, det: int
) -> Iterator[tuple[int, int, int]]:
    """Candidate minima on w + t*u + s*v, returned as t*d, s*d, d."""
    a, b, c = _dot(u, u), _dot(u, v), _dot(v, v)
    p, q = _dot(u, w), _dot(v, w)
    # Interior stationary point of the squared distance, or a minimum on
    # one of the four closed sides. det = a*c - b*b is strictly positive.
    t, s = b * q - c * p, b * p - a * q
    if abs(t) <= det and abs(s) <= det:
        yield t, s, det
        return
    for sign in (-1, 1):
        yield sign * c, max(-c, min(c, -q - sign * b)), c
        yield max(-a, min(a, -p - sign * b)), sign * a, a


def _offset(
    generators: tuple[_IntVector, ...], coefficients: Sequence[int]
) -> _IntVector:
    result = (0, 0, 0)
    for g, t in zip(generators, coefficients, strict=True):
        result = _add(result, _scale(g, t))
    return result


def _closest_on_facet(
    a: _Shape, b: _Shape, delta: _IntVector, i: int, j: int, normal: _IntVector
) -> GeometryQuery | None:
    """Search the visible supporting facet for the global closest difference."""
    generators = a.generators + b.generators
    u, v = generators[i], generators[j]
    # Non-tangent generators must be at their supporting ends. If more
    # than two are tangent, each point has a representation with all but
    # two at ends (move along a linear dependence until hitting a bound).
    choices: list[tuple[int, ...]] = []
    for k, g in enumerate(generators):
        projection = _dot(g, normal)
        if k in (i, j):
            choices.append((0,))
        elif projection:
            choices.append((-1 if projection > 0 else 1,))
        else:
            choices.append((-1, 1))
    for signs in product(*choices):
        w = _add(delta, _offset(generators, signs))
        for t, s, d in _projections(w, u, v, _dot(normal, normal)):
            diff = _add(_scale(w, d), _add(_scale(u, t), _scale(v, s)))
            # The projection criterion for a convex set D = A - B:
            # x minimises |x| iff min(y.x for y in D) == x.x. Here x=diff/d.
            support = _dot(delta, diff) - sum(abs(_dot(g, diff)) for g in generators)
            square = _dot(diff, diff)
            if d * support != square:
                continue
            coefficients = [sign * d for sign in signs]
            coefficients[i], coefficients[j] = t, s
            p = _add(
                _scale(a.centre, d),
                _offset(a.generators, coefficients[: len(a.generators)]),
            )
            denominator = d * a.scale
            return GeometryQuery(
                _root(square, denominator),
                _point(p, denominator),
                _point(_sub(p, diff), denominator),
                _unit(diff),
            )
    return None


def _distance(a: _Shape, b: _Shape) -> GeometryQuery:
    """Project the origin onto the boundary of the Minkowski difference."""
    scale = lcm(a.scale, b.scale)
    a, b = a.rescale(scale), b.rescale(scale)
    delta = _sub(a.centre, b.centre)
    generators = a.generators + b.generators
    depth = None
    separated = False
    for i, j in combinations(range(len(generators)), 2):
        axis = _cross(generators[i], generators[j])
        square = _dot(axis, axis)
        if not square:
            continue
        projection = _dot(delta, axis)
        normal = axis if projection >= 0 else _scale(axis, -1)
        slack = sum(abs(_dot(g, normal)) for g in generators) - abs(projection)
        if slack < 0:
            separated = True
            result = _closest_on_facet(a, b, delta, i, j, normal)
            if result is not None:
                return result
        elif depth is None or slack**2 * depth[1] < depth[0] ** 2 * square:
            depth = (slack, square, normal)
    if separated or depth is None:
        raise ValueError("No supporting feature for geometry query")
    # The closest supporting plane gives translation depth, even for containment.
    slack, square, normal = depth
    distance = -_root(slack**2 * square, scale * square) if slack else 0.0
    return GeometryQuery(distance, None, None, _unit(normal))


def box_distance(a: BoxGeometry, b: BoxGeometry) -> GeometryQuery:
    """Query the Euclidean separation or fixed-orientation translation depth.

    Args:
        a: First copied box. Positive normal points towards it.
        b: Second copied box, commonly a fixture or zone.

    Feature tests use the represented centres, half extents and quaternion
    ratios exactly. A non-zero distance rounding to zero raises ValueError.
    """
    first, second = _box(a), _box(b)
    # Canonical order also swaps the same witnesses for non-unique closest pairs.
    if a.centre_world_m > b.centre_world_m:
        reverse = _distance(second, first)
        return GeometryQuery(
            reverse.signed_distance_m,
            reverse.point_b_world_m,
            reverse.point_a_world_m,
            _scale(reverse.normal_b_to_a_world, -1),
        )
    return _distance(first, second)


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
