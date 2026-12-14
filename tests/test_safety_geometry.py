"""Independent primitive references for placement measurement, without an engine."""

from math import cos, sin, sqrt

import pytest

from brics._placement_geometry import (
    BoxGeometry,
    box_distance,
    capsule_distance,
)


def box(
    centre: tuple[float, float, float] = (0, 0, 0),
    half: tuple[float, float, float] = (1, 1, 1),
    angle: float = 0,
) -> BoxGeometry:
    return BoxGeometry(centre, half, (cos(angle / 2), 0, 0, sin(angle / 2)))


@pytest.mark.parametrize(
    ("centre", "expected"),
    [
        ((3, 0, 0), 1),
        ((3, 4, 0), sqrt(5)),
        ((3, 4, 5), sqrt(14)),
        ((2, 0, 0), 0),
        ((1.999, 0, 0), -0.001),
        ((0, 0, 0), -2),
    ],
)
def test_box_face_edge_corner_touch_and_penetration(
    centre: tuple[float, float, float], expected: float
) -> None:
    query = box_distance(box(centre), box())
    assert query.signed_distance_m == pytest.approx(expected, abs=1e-10)
    reverse = box_distance(box(), box(centre))
    assert reverse.signed_distance_m == pytest.approx(expected, abs=1e-10)
    if expected > 0:
        assert query.point_a_world_m is not None and query.point_b_world_m is not None
        delta = tuple(
            a - b for a, b in zip(query.point_a_world_m, query.point_b_world_m)
        )
        assert sqrt(sum(x * x for x in delta)) == pytest.approx(expected, abs=1e-10)
        assert query.normal_b_to_a_world == pytest.approx(
            tuple(x / expected for x in delta), abs=1e-10
        )
    elif expected < 0:
        assert query.point_a_world_m is None and query.point_b_world_m is None


def test_containment_measures_translation_to_separation_not_overlap_width() -> None:
    assert box_distance(
        box(half=(0.1, 0.2, 0.3)), box()
    ).signed_distance_m == pytest.approx(1.1 * -1)
    assert box_distance(
        box((0.5, 0, 0), (0.1, 0.2, 0.3)), box()
    ).signed_distance_m == pytest.approx(-0.6)


def test_rotated_face_and_edge_have_euclidean_distance() -> None:
    # A square rotated 45 degrees has its rightmost vertex at sqrt(2).
    angle = 0.7853981633974483
    assert box_distance(
        box((3, 0, 0)), box(angle=angle)
    ).signed_distance_m == pytest.approx(2 - sqrt(2), abs=1e-10)
    # Add vertical separation: closest features combine both orthogonal gaps.
    assert box_distance(
        box((3, 0, 3)), box(angle=angle)
    ).signed_distance_m == pytest.approx(sqrt((2 - sqrt(2)) ** 2 + 1), abs=1e-10)


def test_rotated_containment_and_quaternion_sign_equivalence() -> None:
    q = (cos(0.2), sin(0.2), 0, 0)
    a = BoxGeometry((3, 0, 0), (0.3, 0.4, 0.5), q)
    negative = BoxGeometry(a.centre_world_m, a.half_extents_m, tuple(-v for v in q))
    assert box_distance(a, box()) == box_distance(negative, box())
    # A common rigid rotation preserves an independently known face distance.
    b = BoxGeometry((0, 0, 0), (1, 1, 1), q)
    assert box_distance(a, b).signed_distance_m == pytest.approx(1.7, abs=1e-10)


@pytest.mark.parametrize(
    ("start", "end", "radius", "expected"),
    [
        ((2, 0, -2), (2, 0, 2), 0.1, 0.9),
        ((2, 2, -2), (2, 2, 2), 0.1, sqrt(2) - 0.1),
        ((2, 2, 2), (3, 3, 3), 0.1, sqrt(3) - 0.1),
        ((-2, 0, 0), (2, 0, 0), 0.1, -1.1),
        ((0, 0, 0), (0, 0, 0), 0.1, -1.1),
        ((1.1, 0, 0), (1.1, 0, 0), 0.1, 0),
        ((1.099, 0, 0), (1.099, 0, 0), 0.1, -0.001),
        ((0, 0, -2), (0, 0, 2), 0, -1),
    ],
)
def test_full_segment_capsule_and_end_caps(
    start: tuple[float, float, float],
    end: tuple[float, float, float],
    radius: float,
    expected: float,
) -> None:
    result = capsule_distance(start, end, radius, box())
    assert result.signed_distance_m == pytest.approx(expected, abs=1e-10)
    assert capsule_distance(
        end, start, radius, box()
    ).signed_distance_m == pytest.approx(expected, abs=1e-10)


def test_oblique_capsule_uses_both_endpoints() -> None:
    # Diagonal x+y=4, nearest box corner (1,1), perpendicular gap sqrt(2).
    assert capsule_distance(
        (0, 4, 0), (4, 0, 0), 0.2, box()
    ).signed_distance_m == pytest.approx(sqrt(2) - 0.2, abs=1e-10)
    assert capsule_distance(
        (0, 4, 0), (0, 5, 0), 0.2, box()
    ).signed_distance_m == pytest.approx(2.8, abs=1e-10)


@pytest.mark.parametrize(
    "field,value",
    [
        ("centre_world_m", (float("nan"), 0, 0)),
        ("half_extents_m", (0, 1, 1)),
        ("half_extents_m", (-1, 1, 1)),
        ("rotation_world_wxyz", (0, 0, 0, 0)),
        ("rotation_world_wxyz", (2, 0, 0, 0)),
        ("rotation_world_wxyz", (1, 0, 0, float("inf"))),
    ],
)
def test_invalid_geometry_is_rejected(field: str, value: tuple[float, ...]) -> None:
    with pytest.raises((ValueError, TypeError)):
        BoxGeometry(**{field: value})


def test_float32_quaternion_rounding_is_normalised_without_moving_the_centre() -> None:
    a = BoxGeometry((3, 0, 0), (1, 1, 1), (1.00000002, 0, 0, 0))
    assert box_distance(a, box()).signed_distance_m == 1


def test_common_oblique_3d_rotation_preserves_independent_feature_distances() -> None:
    angle = 0.63
    q = (cos(angle / 2), *(sin(angle / 2) / sqrt(3) for _ in range(3)))
    axis = (1 / sqrt(3),) * 3
    for p, expected in (
        ((3, 0, 0), 1),
        ((3, 4, 0), sqrt(5)),
        ((3, 4, 5), sqrt(14)),
        ((1.999, 0, 0), -0.001),
    ):
        # Independent Rodrigues rotation, applied to both boxes. Rigid isometry
        # preserves the known face/edge/corner reference and penetration depth.
        cross = (
            axis[1] * p[2] - axis[2] * p[1],
            axis[2] * p[0] - axis[0] * p[2],
            axis[0] * p[1] - axis[1] * p[0],
        )
        dot = sum(axis[i] * p[i] for i in range(3))
        centre = tuple(
            p[i] * cos(angle) + cross[i] * sin(angle) + axis[i] * dot * (1 - cos(angle))
            for i in range(3)
        )
        a = BoxGeometry(centre, (1, 1, 1), q)
        b = BoxGeometry((0, 0, 0), (1, 1, 1), q)
        assert box_distance(a, b).signed_distance_m == pytest.approx(
            expected, abs=1e-10
        )


def test_nearly_parallel_crossing_support_edges_preserve_tiny_euclidean_gap() -> None:
    # Both cross sections are diamonds in YZ. Their upper/lower long edges cross
    # at XY=0, so the independent closest distance is exactly the vertical gap.
    tilt, azimuth = 0.7853981633974483, 1e-8
    q1 = (cos(tilt / 2), sin(tilt / 2), 0, 0)
    q2 = (
        cos(azimuth / 2) * cos(tilt / 2),
        cos(azimuth / 2) * sin(tilt / 2),
        sin(azimuth / 2) * sin(tilt / 2),
        sin(azimuth / 2) * cos(tilt / 2),
    )
    gap = 1e-9
    a = BoxGeometry((0, 0, 0), (1, 0.05, 0.05), q1)
    b = BoxGeometry((0, 0, 0.1 * sqrt(2) + gap), (1, 0.05, 0.05), q2)
    query = box_distance(a, b)
    assert query.signed_distance_m == pytest.approx(gap, abs=1e-10)
    assert query.point_a_world_m == pytest.approx((0, 0, 0.05 * sqrt(2)), abs=1e-8)
    assert query.point_b_world_m == pytest.approx(
        (0, 0, 0.05 * sqrt(2) + gap), abs=1e-8
    )
