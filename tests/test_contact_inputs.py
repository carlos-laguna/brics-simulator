"""Plain receiving-fixture contract, without optional engine imports."""

from dataclasses import FrozenInstanceError

import pytest

from brics.examples.actuation import ActuationConfig, VelocityCommand
from brics.examples.contact import ContactConfig, contact_reference
from brics.examples.wind import WindConfig


def test_reference_profiles_and_geometry_are_explicit_and_immutable() -> None:
    clean = contact_reference("seat", device="cpu")
    assert clean.wind.actuation.commands == (VelocityCommand(0, -0.02),)
    assert clean.wind.actuation.steps == 1500
    assert clean.fixture_offset_x_m == 0
    assert clean.initial_floor_gap_m == 0.02
    rim = contact_reference("rim", device="cpu")
    assert rim.fixture_offset_x_m == 0.11
    assert rim.wind.actuation.steps == 500
    with pytest.raises(FrozenInstanceError):
        clean.fixture_offset_x_m = 0.1  # type: ignore[misc]


@pytest.mark.parametrize("name", ["fixture_offset_x_m", "initial_floor_gap_m"])
@pytest.mark.parametrize("value", [True, "bad", float("nan"), float("inf")])
def test_contact_geometry_rejects_non_real_and_nonfinite(
    name: str, value: object
) -> None:
    with pytest.raises((TypeError, ValueError)):
        ContactConfig(**{name: value})  # type: ignore[arg-type]


@pytest.mark.parametrize("gap", [-0.001, 0.0, 0.01, 0.031])
def test_ordinary_contact_family_rejects_initial_touch_overlap_and_large_gap(
    gap: float,
) -> None:
    with pytest.raises(ValueError, match="gap"):
        ContactConfig(initial_floor_gap_m=gap)


def test_contact_keeps_disturbed_initial_and_original_budget_constraints() -> None:
    with pytest.raises(ValueError, match="angle"):
        ContactConfig(WindConfig(ActuationConfig(initial_angle_rad=0.02)))
    with pytest.raises(TypeError, match="WindConfig"):
        ContactConfig(wind=None)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="offset"):
        ContactConfig(fixture_offset_x_m=0.121)
    with pytest.raises(ValueError, match="reference"):
        contact_reference("unknown")  # type: ignore[arg-type]
    zero = contact_reference("seat", steps=0)
    assert zero.wind.actuation.commands == ()
    assert zero.wind.actuation.steps == 0
