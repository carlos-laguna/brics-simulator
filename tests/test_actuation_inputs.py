"""Engine-free contract checks for the bounded native velocity servo."""

from dataclasses import FrozenInstanceError
from fractions import Fraction
from typing import Any

import pytest

from brics.examples.actuation import ActuationConfig, VelocityCommand


def test_schedule_owns_immutable_commands_and_preserves_exact_steps() -> None:
    commands = [VelocityCommand(0, Fraction(-1, 10)), VelocityCommand(37, 0.05)]
    config = ActuationConfig(commands=commands, steps=40)  # type: ignore[arg-type]
    commands.clear()
    assert config.commands == (VelocityCommand(0, -0.1), VelocityCommand(37, 0.05))
    assert type(config.commands[0].velocity_z_world_m_s) is float
    with pytest.raises(FrozenInstanceError):
        config.steps = 41  # type: ignore[misc]


@pytest.mark.parametrize("value", [True, 1.5, "2", None])
def test_command_boundaries_reject_non_integer_steps(value: Any) -> None:
    with pytest.raises(TypeError, match="step"):
        VelocityCommand(value, 0)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_requests_fail_before_engine(value: float) -> None:
    with pytest.raises(ValueError, match="finite"):
        VelocityCommand(0, value)


@pytest.mark.parametrize("value", [True, "0", None])
def test_request_requires_real_scalar(value: Any) -> None:
    with pytest.raises(TypeError):
        VelocityCommand(0, value)


@pytest.mark.parametrize("steps", [(-1,), (2, 2), (3, 2), (40,)])
def test_schedule_rejects_negative_duplicate_out_of_order_or_unconsumed_events(
    steps: tuple[int, ...],
) -> None:
    with pytest.raises(ValueError, match="step|order|schedule"):
        ActuationConfig(commands=tuple(VelocityCommand(k, 0) for k in steps), steps=40)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("time_step_s", 0.004),
        ("time_step_s", 0.0005),
        ("time_step_s", float("nan")),
        ("steps", -1),
        ("steps", 3001),
        ("effort_limit_n", 18),
        ("effort_limit_n", 26),
        ("initial_angle_rad", 0.051),
        ("device", "cuda"),
        ("commands", (object(),)),
    ],
)
def test_invalid_config_is_distinct_from_valid_saturating_request(
    field: str,
    value: Any,
) -> None:
    with pytest.raises((TypeError, ValueError)):
        ActuationConfig(**{field: value})
    assert (
        ActuationConfig(commands=(VelocityCommand(0, 1e300),))
        .commands[0]
        .velocity_z_world_m_s
        == 1e300
    )


def test_initial_hold_and_empty_zero_step_episode_are_explicit() -> None:
    assert ActuationConfig(steps=0).commands == ()
    assert ActuationConfig().commands == ()
