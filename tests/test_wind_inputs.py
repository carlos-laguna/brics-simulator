"""Engine-free bounds and immutable integer timing for prescribed payload loads."""

from dataclasses import FrozenInstanceError, replace
from fractions import Fraction
from typing import Any

import pytest

from brics.examples.actuation import ActuationConfig, VelocityCommand
from brics.examples.wind import RectangularGust, WindConfig


def test_signed_loads_are_normalised_without_saturation() -> None:
    gust = RectangularGust(7, 13, Fraction(-1, 5))
    config = WindConfig(ActuationConfig(steps=20), Fraction(1, 5), gust)
    assert type(config.baseline_force_x_world_n) is float
    assert type(gust.increment_force_x_world_n) is float
    assert config.baseline_force_x_world_n == 0.2
    assert config.gust == gust and gust.start_step == 7 and gust.duration_steps == 13
    with pytest.raises(FrozenInstanceError):
        config.baseline_force_x_world_n = 0  # type: ignore[misc]


@pytest.mark.parametrize("field", ["start_step", "duration_steps"])
@pytest.mark.parametrize("value", [True, 1.5, "2", None])
def test_gust_timing_rejects_fractional_boolean_and_non_integer_inputs(
    field: str, value: Any
) -> None:
    values: dict[str, Any] = {
        "start_step": 2,
        "duration_steps": 4,
        "increment_force_x_world_n": 0.1,
    }
    values[field] = value
    with pytest.raises(TypeError, match="step"):
        RectangularGust(**values)


@pytest.mark.parametrize("start,duration", [(-1, 1), (0, 0), (2, -1)])
def test_gust_requires_nonnegative_onset_and_positive_duration(
    start: int, duration: int
) -> None:
    with pytest.raises(ValueError, match="step"):
        RectangularGust(start, duration, 0.1)


@pytest.mark.parametrize("value", [True, "0.1", None, complex(0.1)])
def test_load_requires_real_non_boolean_input(value: Any) -> None:
    with pytest.raises(TypeError):
        WindConfig(baseline_force_x_world_n=value)
    with pytest.raises(TypeError):
        RectangularGust(0, 1, value)


@pytest.mark.parametrize(
    "value", [float("nan"), float("inf"), -float("inf"), 0.20001, -0.20001, 1e308]
)
def test_invalid_force_is_rejected_instead_of_clipped(value: float) -> None:
    with pytest.raises(ValueError):
        WindConfig(baseline_force_x_world_n=value)
    with pytest.raises(ValueError):
        RectangularGust(0, 1, value)


@pytest.mark.parametrize("sign", [-1, 1])
def test_composition_bound_checks_the_sum_separately(sign: int) -> None:
    with pytest.raises(ValueError, match="total"):
        WindConfig(
            baseline_force_x_world_n=sign * 0.15, gust=RectangularGust(0, 1, sign * 0.1)
        )
    assert WindConfig(
        baseline_force_x_world_n=sign * 0.2, gust=RectangularGust(0, 1, -sign * 0.2)
    )


@pytest.mark.parametrize("start,duration", [(20, 1), (19, 2), (0, 21)])
def test_gust_outside_original_episode_is_rejected(start: int, duration: int) -> None:
    with pytest.raises(ValueError, match="episode"):
        WindConfig(ActuationConfig(steps=20), 0, RectangularGust(start, duration, 0.1))


def test_zero_steps_zero_amplitude_and_episode_end_have_explicit_meanings() -> None:
    assert WindConfig(ActuationConfig(steps=0), 0.2).gust is None
    with pytest.raises(ValueError, match="episode"):
        WindConfig(ActuationConfig(steps=0), 0, RectangularGust(0, 1, 0))
    config = WindConfig(ActuationConfig(steps=20), 0, RectangularGust(0, 20, 0))
    assert config.gust.duration_steps == config.actuation.steps


def test_disturbed_initial_angle_is_narrower_without_changing_actuation() -> None:
    original = ActuationConfig(initial_angle_rad=0.05)
    assert WindConfig(original).actuation == original
    with pytest.raises(ValueError, match="angle"):
        WindConfig(original, 0.2)
    assert WindConfig(replace(original, initial_angle_rad=0.01), 0.2)


def test_wind_owns_one_profile_and_preserves_original_servo_schedule() -> None:
    original = ActuationConfig(commands=(VelocityCommand(7, -0.05),))
    config = WindConfig(original, 0.1, RectangularGust(7, 13, 0.1))
    assert config.actuation is original
    with pytest.raises(TypeError):
        WindConfig(None)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        WindConfig(gust=[RectangularGust(0, 1, 0.1)])  # type: ignore[arg-type]
