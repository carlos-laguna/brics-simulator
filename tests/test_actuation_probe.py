"""Finite, complete comparison and separate replay/restore outcomes."""

from dataclasses import fields, replace
from typing import Any

import pytest

from brics.actuation_probe import ActuationProbeConfig, compare_actuation_trajectories
from brics.examples.actuation import ActuationConfig, ActuationSample


def samples() -> list[ActuationSample]:
    initial = ActuationSample(
        0,
        0.0,
        (0.0, 0.0, -1.0004),
        (1.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        0.0,
        0.0,
        1.0004,
        "extended",
    )
    later = replace(
        initial,
        step_index=1,
        time_s=0.002,
        tension_n=9.81,
        tension_time_s=0.0,
        loading_state="loaded",
        requested_velocity_z_world_m_s=-0.08,
        applied_velocity_z_world_m_s=-0.05,
        native_input_m_s=-0.050000000745,
        command_time_s=0.0,
        request_step_index=0,
        schedule_index=0,
        actuator_effort_n=14.62,
        generalised_actuation_n=14.62,
        actuator_time_s=0.0,
        joint_limit_force_n=0.0,
        joint_limit_state="none",
        speed_limited=True,
        effort_saturated=False,
    )
    return [initial, later]


@pytest.mark.parametrize("field", [f.name for f in fields(ActuationSample)])
def test_every_observed_quantity_is_compared_with_first_divergence(field: str) -> None:
    reference = samples()
    value = getattr(reference[-1], field)
    changed: Any = (
        tuple(v + 0.01 for v in value)
        if isinstance(value, tuple)
        else not value
        if isinstance(value, bool)
        else value + "-wrong"
        if isinstance(value, str)
        else value + 1
        if isinstance(value, int)
        else value + 0.01
    )
    candidate = [reference[0], replace(reference[-1], **{field: changed})]
    if field == "step_index":
        # Compare two absolute singleton suffixes. A gap within either is invalid.
        reference, candidate = reference[1:], candidate[1:]
    comparison = compare_actuation_trajectories(reference, candidate)
    assert not comparison.identical
    assert comparison.first_divergence.field == field


@pytest.mark.parametrize("side", ["reference", "candidate"])
@pytest.mark.parametrize(
    "field",
    [
        "actuator_effort_n",
        "native_input_m_s",
        "joint_limit_force_n",
        "joint_velocity_m_s",
        "command_time_s",
        "position_world_m",
    ],
)
@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_later_nonfinite_values_are_execution_failures(
    side: str, field: str, value: float
) -> None:
    reference = samples()
    candidate = list(reference)
    rows = reference if side == "reference" else candidate
    rows[-1] = replace(
        rows[-1], **{field: (0.0, 0.0, value) if field == "position_world_m" else value}
    )
    with pytest.raises(ValueError, match="Non-finite"):
        compare_actuation_trajectories(reference, candidate)


def test_difference_overflow_and_availability_mismatch_cannot_pass() -> None:
    reference = samples()
    candidate = list(reference)
    reference[-1] = replace(reference[-1], actuator_effort_n=1e308)
    candidate[-1] = replace(candidate[-1], actuator_effort_n=-1e308)
    with pytest.raises(ValueError, match="difference"):
        compare_actuation_trajectories(reference, candidate)
    reference = samples()
    candidate = [reference[0], replace(reference[-1], native_input_m_s=None)]
    assert not compare_actuation_trajectories(reference, candidate).identical


def test_probe_keeps_original_configuration_and_requires_remaining_steps() -> None:
    config = ActuationConfig(steps=40)
    assert ActuationProbeConfig(config, 0, "divergent").scene is config
    with pytest.raises(ValueError):
        ActuationProbeConfig(config, 40)
    with pytest.raises(TypeError):
        ActuationProbeConfig(config, True)
    with pytest.raises(ValueError):
        ActuationProbeConfig(config, 1, "different")  # type: ignore[arg-type]


@pytest.mark.parametrize(
    "field", ["step_index", "request_step_index", "schedule_index"]
)
@pytest.mark.parametrize("value", [float("nan"), True, 1.5])
def test_malformed_indices_are_not_discrete_matches(field: str, value: Any) -> None:
    rows = samples()
    rows[-1] = replace(rows[-1], **{field: value})
    with pytest.raises(TypeError, match="index"):
        compare_actuation_trajectories(rows, rows)
