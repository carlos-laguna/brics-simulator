"""The taut reference envelope is validated without optional engine imports."""

from dataclasses import FrozenInstanceError
from typing import Any

import pytest

from brics.examples.pendulum import PendulumConfig, simulate_pendulum


@pytest.mark.parametrize(
    "field",
    [
        "mass_kg",
        "nominal_length_m",
        "gravity_z_m_s2",
        "initial_angle_rad",
        "time_step_s",
    ],
)
@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_inputs_are_rejected(field: str, value: float) -> None:
    with pytest.raises(ValueError, match=field):
        PendulumConfig(**{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("mass_kg", 0.49),
        ("mass_kg", 2.01),
        ("nominal_length_m", 0.49),
        ("nominal_length_m", 2.01),
        ("gravity_z_m_s2", -20.01),
        ("gravity_z_m_s2", -0.99),
        ("initial_angle_rad", -0.051),
        ("initial_angle_rad", 0.051),
        ("time_step_s", 0.0009),
        ("time_step_s", 0.0041),
        ("steps", -1),
        ("steps", 3001),
        ("device", "cuda"),
        ("device", "cuda:-1"),
        ("device", None),
    ],
)
def test_inputs_outside_supported_envelope_are_rejected(field: str, value: Any) -> None:
    with pytest.raises(ValueError, match=field):
        PendulumConfig(**{field: value})


@pytest.mark.parametrize("value", [True, 1.5, "2", None])
def test_step_count_requires_an_integer(value: Any) -> None:
    with pytest.raises(TypeError, match="steps"):
        PendulumConfig(steps=value)


@pytest.mark.parametrize("value", [True, "1", None])
def test_physical_inputs_require_real_numbers(value: Any) -> None:
    with pytest.raises(TypeError, match="mass_kg"):
        PendulumConfig(mass_kg=value)


def test_configuration_is_immutable() -> None:
    config = PendulumConfig(steps=0)
    with pytest.raises(FrozenInstanceError):
        config.steps = 1  # type: ignore[misc]


def test_simulation_validates_public_config_boundary() -> None:
    with pytest.raises(TypeError, match="PendulumConfig"):
        simulate_pendulum(None)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    "extension,speed", [(-0.01, -0.08), (-0.01, 0.08), (0.0004, -0.08), (0, 0)]
)
def test_transition_initial_conditions_are_explicit(
    extension: float, speed: float
) -> None:
    config = PendulumConfig(
        initial_extension_m=extension,
        initial_radial_velocity_m_s=speed,
        time_step_s=0.0005,
        steps=400,
    )
    assert config.initial_extension_m == extension
    assert config.initial_radial_velocity_m_s == speed


@pytest.mark.parametrize(
    "field", ["initial_extension_m", "initial_radial_velocity_m_s"]
)
@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
def test_transition_inputs_must_be_finite(field: str, value: float) -> None:
    with pytest.raises(ValueError, match=field):
        PendulumConfig(**{field: value})


@pytest.mark.parametrize(
    "field", ["initial_extension_m", "initial_radial_velocity_m_s"]
)
@pytest.mark.parametrize("value", [True, "0", None])
def test_transition_inputs_must_be_real(field: str, value: Any) -> None:
    with pytest.raises(TypeError, match=field):
        PendulumConfig(**{field: value})


@pytest.mark.parametrize(
    "changes",
    [
        {"initial_extension_m": -0.01001},
        {"initial_extension_m": 0.00041},
        {"initial_radial_velocity_m_s": -0.0801},
        {"initial_radial_velocity_m_s": 0.0801},
        {"nominal_length_m": 0.5},
        {"gravity_z_m_s2": -10},
        {"time_step_s": 0.001},
        {"time_step_s": 0.00024},
        {"steps": 401},
    ],
)
def test_transition_envelope_rejects_unverified_inputs(
    changes: dict[str, float],
) -> None:
    values = {"initial_extension_m": -0.01, "time_step_s": 0.0005, "steps": 400}
    values.update(changes)
    with pytest.raises(ValueError):
        PendulumConfig(**values)


def test_original_positional_configuration_keeps_its_preload_and_rest() -> None:
    config = PendulumConfig(1.5, 2, -0.02, -3, 0.001, 0, "cpu")
    assert config.initial_extension_m == 0.0004
    assert config.initial_radial_velocity_m_s == 0
