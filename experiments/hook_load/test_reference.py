"""Check the design arithmetic and pin comparisons without OpenUSD."""

import math

import pytest

from .reference import BODIES, EYE, SEAT, check_sling


def test_transverse_eye_error_passes_length_but_fails_position() -> None:
    seat = (0.04, 0, 1.60)
    check_sling(seat, (0.49, 0, 1.00), -1, 0.75)
    # Local X becomes world Y under the block's positive quarter turn.
    shifted = (0.49, 0.001, 1.00)
    assert math.dist(seat, shifted) - 0.75 == pytest.approx(6.667e-7, abs=1e-10)
    with pytest.raises(ValueError, match="Eye"):
        check_sling(seat, shifted, -1, 0.75)


@pytest.mark.parametrize("maximum", [-1, 0, 0.751, math.nan, math.inf])
def test_only_a_finite_design_maximum_is_valid(maximum: float) -> None:
    with pytest.raises(ValueError, match="maximum"):
        check_sling(SEAT, EYE, -1, maximum)


@pytest.mark.parametrize("minimum", [0, 0.75, math.nan, -math.inf])
def test_minimum_must_be_disabled(minimum: float) -> None:
    with pytest.raises(ValueError, match="minimum"):
        check_sling(SEAT, EYE, minimum, 0.75)


def test_design_uses_local_box_inertias_about_the_centres_of_mass() -> None:
    for body in BODIES.values():
        a, b, c = body.size_m
        squares = (b * b + c * c, a * a + c * c, a * a + b * b)
        assert body.inertia_body_kg_m2 == pytest.approx(
            [body.mass_kg * s / 12 for s in squares], rel=1e-14
        )
