"""Near-contact references for the represented inputs, independent of native physics."""

from fractions import Fraction
from math import hypot, inf, nextafter, ulp

import pytest

from brics._placement_geometry import BoxGeometry, box_distance, capsule_distance

_PAYLOAD_HALF_M = 0.05000000074505806
_ZONE_X_M = 0.06000000074505806


@pytest.mark.parametrize(
    "x,half",
    [
        pytest.param(_ZONE_X_M, 0.01, id="rounded-sum"),
        pytest.param(nextafter(_ZONE_X_M, -inf), 0.01, id="one-below"),
        pytest.param(nextafter(_ZONE_X_M, inf), 0.01, id="one-above"),
        pytest.param(_PAYLOAD_HALF_M + 1 / 64, 1 / 64, id="exact-contact"),
        pytest.param(_ZONE_X_M - 1e-9, 0.01, id="one-nm-overlap"),
        pytest.param(_ZONE_X_M + 1e-9, 0.01, id="one-nm-clear"),
    ],
)
@pytest.mark.parametrize("reverse", [False, True], ids=["payload-first", "zone-first"])
def test_signed_face_distance_survives_world_point_rounding(
    x: float, half: float, reverse: bool
) -> None:
    a = BoxGeometry((0, 0, -1), (_PAYLOAD_HALF_M,) * 3)
    b = BoxGeometry((x, 0, -1), (half, 0.1, 0.1))
    face = Fraction(x) - Fraction(half)
    expected = float(face - Fraction(_PAYLOAD_HALF_M))
    result = box_distance(b, a) if reverse else box_distance(a, b)
    assert result.signed_distance_m == expected
    assert result.normal_b_to_a_world == (1 if reverse else -1, 0, 0)
    p, q = result.point_a_world_m, result.point_b_world_m
    if expected <= 0:
        assert p is q is None
    else:
        if reverse:
            p, q = q, p
        assert p is not None and q is not None
        assert p[0] == _PAYLOAD_HALF_M and q[0] == float(face)
        assert p[1:] == q[1:]
        assert abs(p[1]) <= _PAYLOAD_HALF_M and abs(p[2] + 1) <= _PAYLOAD_HALF_M
        if x == _ZONE_X_M:
            assert p == q and expected == 2**-59


@pytest.mark.parametrize("count", [2, 3], ids=["edge", "corner"])
def test_diagonal_separation_and_normal_use_all_unrounded_gaps(count: int) -> None:
    x = (_ZONE_X_M, nextafter(_ZONE_X_M, inf), _ZONE_X_M)[:count]
    a = BoxGeometry(half_extents_m=(_PAYLOAD_HALF_M,) * 3)
    b = BoxGeometry(x + (0,) * (3 - count), (0.01,) * 3)
    gaps = tuple(
        float(Fraction(v) - Fraction(0.01) - Fraction(_PAYLOAD_HALF_M)) for v in x
    ) + (0,) * (3 - count)
    expected = hypot(*gaps)
    ab, ba = box_distance(a, b), box_distance(b, a)
    assert abs(ab.signed_distance_m - expected) <= ulp(expected)
    assert ab.signed_distance_m == ba.signed_distance_m
    assert ab.normal_b_to_a_world == pytest.approx(
        tuple(-v / expected for v in gaps), abs=1e-15
    )
    assert ba.normal_b_to_a_world == tuple(-v for v in ab.normal_b_to_a_world)
    assert ab.point_a_world_m == ba.point_b_world_m
    assert ab.point_b_world_m == ba.point_a_world_m


@pytest.mark.parametrize("x", [nextafter(2.0, -inf), 2.0, nextafter(2.0, inf)])
def test_relative_yaw_has_exact_vertex_support_and_adjacent_distances(x: float) -> None:
    # tan(yaw/2) = 1/2 gives cos = 3/5 and sin = 4/5 even after
    # normalisation. The local corner (-1, 1/2) rotates to (-1, -1/2).
    a = BoxGeometry()
    b = BoxGeometry((x, 0, 0), (1, 0.5, 0.5), (0.89443, 0, 0, 0.447215))
    negative = BoxGeometry((x, 0, 0), (1, 0.5, 0.5), (-0.89443, 0, 0, -0.447215))
    result = box_distance(b, a)
    assert result == box_distance(negative, a)
    assert result.signed_distance_m == box_distance(a, b).signed_distance_m == x - 2
    assert result.normal_b_to_a_world == (1, 0, 0)
    if x > 2:
        assert result.point_a_world_m is not None
        assert result.point_a_world_m[:2] == (x - 1, -0.5)


def test_oblique_common_rotation_and_translation_preserve_exact_touch() -> None:
    # A 120 degree turn about (1,1,1) cycles XYZ exactly, including the face normal.
    q = (0.5,) * 4
    a = BoxGeometry((8, -4, 2), (0.5, 1, 2), q)
    for y in (-3.0, nextafter(-3.0, inf), nextafter(-3.0, -inf)):
        b = BoxGeometry((8, y, 2), (0.5, 1, 2), q)
        result = box_distance(a, b)
        assert result.signed_distance_m == y + 3
        assert result.normal_b_to_a_world == (0, -1, 0)


def test_tiny_edges_remain_distinct_even_at_a_large_world_origin() -> None:
    # Reconstructing vertices in world floats collapses the entire inner box.
    tiny = 2.0**-80
    a = BoxGeometry((1000, 0, 0), (tiny,) * 3)
    b = BoxGeometry((1001, 0, 0), (1, 1, 1))
    assert box_distance(a, b).signed_distance_m == -tiny
    assert box_distance(b, a).signed_distance_m == -tiny
    outer = BoxGeometry((1000, 0, 0), (4 * tiny,) * 3)
    tied = box_distance(a, outer)
    assert tied == box_distance(a, outer)
    assert tied.signed_distance_m == -5 * tiny
    assert tied.point_a_world_m is tied.point_b_world_m is None
    assert sorted(map(abs, tied.normal_b_to_a_world)) == [0, 0, 1]


def test_smallest_binary64_face_separation_does_not_underflow_when_squared() -> None:
    tiny = ulp(0.0)
    a = BoxGeometry((3 * tiny, 0, 0), (tiny, 1, 1))
    b = BoxGeometry(half_extents_m=(tiny, 1, 1))
    assert box_distance(a, b).signed_distance_m == tiny


@pytest.mark.parametrize("count", [2, 3], ids=["edge", "corner"])
def test_exact_tied_contact_has_a_supporting_direction_but_no_points(
    count: int,
) -> None:
    a = BoxGeometry((2,) * count + (0,) * (3 - count))
    b = BoxGeometry()
    result = box_distance(a, b)
    assert result == box_distance(a, b)
    assert result.signed_distance_m == 0
    assert result.point_a_world_m is result.point_b_world_m is None
    assert sum(result.normal_b_to_a_world[:count]) == 1
    assert hypot(*result.normal_b_to_a_world) == 1


@pytest.mark.parametrize(
    "x", [nextafter(0.002001, -inf), 0.002001, nextafter(0.002001, inf)]
)
def test_rigging_surface_preserves_residual_after_radius_subtraction(x: float) -> None:
    box = BoxGeometry((x, 0, -0.5), (1e-6, 0.1, 0.1))
    expected = float(Fraction(x) - Fraction(1e-6) - Fraction(0.002))
    start, end = (0, 0, 0), (0, 0, -1)
    query = capsule_distance(start, end, 0.002, box)
    assert query == capsule_distance(end, start, 0.002, box)
    assert query.signed_distance_m == expected
    assert query.normal_b_to_a_world == (-1, 0, 0)
    if expected > 0:
        assert query.point_a_world_m is not None and query.point_b_world_m is not None
        assert query.point_a_world_m[0] == 0.002
        assert query.point_b_world_m[0] == x - 1e-6
        assert query.point_a_world_m[1:] == query.point_b_world_m[1:]
        assert -0.6 <= query.point_a_world_m[2] <= -0.4
    else:
        assert query.point_a_world_m is query.point_b_world_m is None


def test_zero_length_zero_radius_capsule_has_euclidean_corner_gap() -> None:
    gap = ulp(1.0)
    p = (1 + gap, 1 + gap, 1 + gap)
    result = capsule_distance(p, p, 0, BoxGeometry())
    assert result.signed_distance_m == hypot(gap, gap, gap)
    assert result.point_a_world_m == p
    assert result.point_b_world_m == (1, 1, 1)
    assert result.normal_b_to_a_world == pytest.approx((3**-0.5,) * 3, abs=1e-15)


def test_capsule_touch_and_containment_have_no_separated_witnesses() -> None:
    for x, distance in ((1.125, 0.0), (0.25, -0.875)):
        result = capsule_distance((x, 0, -2), (x, 0, 2), 0.125, BoxGeometry())
        assert result.signed_distance_m == distance
        assert result.normal_b_to_a_world == (1, 0, 0)
        assert result.point_a_world_m is result.point_b_world_m is None


@pytest.mark.parametrize("bad", [inf, float("nan"), True])
def test_invalid_capsule_coordinates_and_radius_are_rejected(bad: float) -> None:
    with pytest.raises((ValueError, TypeError)):
        capsule_distance((0, 0, 0), (bad, 0, 0), 0, BoxGeometry())
    with pytest.raises((ValueError, TypeError)):
        capsule_distance((0, 0, 0), (0, 0, 0), bad, BoxGeometry())


@pytest.mark.parametrize("z", [nextafter(2.0, -inf), 2.0, nextafter(2.0, inf)])
def test_crossing_interior_edges_resolve_vertical_gap_and_translation(z: float) -> None:
    # Two 3:4:5 rotations, about X and Y. The respective supporting edges
    # run along X at (y,z)=(-1/2,1) and Y at (x,z)=(-1/2,z-1).
    a = BoxGeometry((0, 0, 0), (2, 0.5, 1), (0.89443, 0.447215, 0, 0))
    b = BoxGeometry((0, 0, z), (0.5, 2, 1), (0.89443, 0, 0.447215, 0))
    ab, ba = box_distance(a, b), box_distance(b, a)
    assert ab.signed_distance_m == ba.signed_distance_m == z - 2
    assert ab.normal_b_to_a_world == (0, 0, -1)
    assert ba.normal_b_to_a_world == (0, 0, 1)
    if z > 2:
        assert ab.point_a_world_m == ba.point_b_world_m == (-0.5, -0.5, 1)
        assert ab.point_b_world_m == ba.point_a_world_m == (-0.5, -0.5, z - 1)
    else:
        assert ab.point_a_world_m is ab.point_b_world_m is None


def test_nonzero_overlap_below_binary64_resolution_is_not_reported_as_touch() -> None:
    # At X=1/8, a yaw of roughly twice the smallest subnormal adds less
    # than half a subnormal to the half span. No binary64 depth can express it.
    a = BoxGeometry(
        half_extents_m=(0.125,) * 3, rotation_world_wxyz=(1, 0, 0, ulp(0.0))
    )
    b = BoxGeometry((0.25, 0, 0), (0.125,) * 3)
    with pytest.raises(ValueError, match="binary64"):
        box_distance(a, b)
