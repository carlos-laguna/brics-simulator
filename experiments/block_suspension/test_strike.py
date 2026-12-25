"""Falsify a top strike using finite features and actual CPU reactions."""

import os
from math import cos, sin, sqrt

import pytest

pytestmark = [
    pytest.mark.cpu,
    pytest.mark.skipif(
        os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
        reason="Set BRICS_RUN_CPU_TESTS=1 to check guide strikes on CPU",
    ),
]


def test_pitched_bottom_crosses_the_inner_edge_before_its_outer_vertices() -> None:
    from math import tan

    from .guide import clearance

    # Rotate the home yaw about world Y. No bottom vertex in the slab
    # reaches the top, but the underside cuts the inner edge of the guide.
    pitch = -0.010
    w, y = cos(pitch / 2) / sqrt(2), sin(pitch / 2) / sqrt(2)
    x, z = 0.444, 0.71342
    result = clearance((x, 0, z), (w, y, y, w))
    vertex = z - 0.360 * sin(pitch) - 0.150 * cos(pitch) - 0.567
    edge = z - (0.800 - x) * tan(pitch) - 0.150 / cos(pitch) - 0.567
    assert vertex > 2e-5 and edge < -2e-5
    assert result.gap_m == pytest.approx(edge, abs=1e-6)


def test_only_the_overhanging_side_can_reach_the_top() -> None:
    from .guide import clearance

    home = (sqrt(0.5), 0.0, 0.0, sqrt(0.5))
    for x, width in (
        (0.430, -0.010),
        (0.4399, -0.0001),
        (0.4401, 0.0001),
        (0.444, 0.004),
    ):
        result = clearance((x, 0, 0.7169), home)
        assert result.overlap_m == pytest.approx(width, abs=1e-6)
        assert result.bottom_m == pytest.approx(-0.0001, abs=1e-6)
        if width > 0:
            assert result.gap_m == pytest.approx(-0.0001, abs=1e-6)
        else:
            assert result.gap_m is None


@pytest.mark.parametrize(
    "x,y,z,reason",
    [
        (0.440, 0.0, 0.717, "ambiguous"),
        (0.416, 0.0, 0.717, "Casting"),
        (0.444, 0.013, 0.717, "Casting"),
        (0.444, -0.012, 0.717, "Casting"),
        (0.430, -0.010, 0.719, "Band"),
        (0.430, -0.006, 0.680, "Rivet"),
        (0.430, 0.0, 0.300, "seat"),
    ],
)
def test_unresolved_edge_and_other_surfaces_fail(
    x: float, y: float, z: float, reason: str
) -> None:
    from .guide import clearance

    with pytest.raises(ValueError, match=reason):
        clearance((x, y, z), (sqrt(0.5), 0, 0, sqrt(0.5)))
