"""Complete finite comparisons retain force timing and distinguish failed execution."""

from dataclasses import fields, replace
from typing import Any

import pytest

from brics.examples.actuation import ActuationConfig
from brics.examples.wind import WindConfig, WindSample
from brics.wind_probe import WindProbeConfig, compare_wind_trajectories
from tests.test_actuation_probe import samples as servo_samples


def samples() -> list[WindSample]:
    initial, later = servo_samples()
    return [
        WindSample(initial),
        WindSample(
            later,
            (0.2, 0, 0),
            (0.2, 0, 0),
            (0.20000000298023224, 0, 0),
            (0, 0, 0),
            (0.20000000298023224, 0, 0),
            (0, 0, 0),
            (0, 0, -1.0004),
            (0, 0, -1.0004),
            0,
            0,
            0,
            "gust",
        ),
    ]


@pytest.mark.parametrize(
    "name", [f.name for f in fields(WindSample) if f.name != "actuation"]
)
def test_every_wind_field_and_its_availability_are_compared(name: str) -> None:
    rows = samples()
    value = getattr(rows[-1], name)
    changed: Any = (
        tuple(v + 0.01 for v in value)
        if isinstance(value, tuple)
        else "after-gust"
        if isinstance(value, str)
        else value + 0.01
    )
    actual = [rows[0], replace(rows[-1], **{name: changed})]
    comparison = compare_wind_trajectories(rows, actual)
    assert not comparison.identical and comparison.first_divergence.field == name
    assert comparison.first_divergence.reference_sample == rows[-1]
    assert not compare_wind_trajectories(
        rows, [rows[0], replace(rows[-1], **{name: None})]
    ).identical


@pytest.mark.parametrize("side", ["reference", "candidate"])
@pytest.mark.parametrize(
    "name",
    [f.name for f in fields(WindSample) if f.name not in ("actuation", "wind_phase")],
)
@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_later_nonfinite_wind_values_fail_on_both_sides(
    side: str, name: str, value: float
) -> None:
    rows = samples()
    actual = list(rows)
    target = rows if side == "reference" else actual
    previous = getattr(target[-1], name)
    target[-1] = replace(
        target[-1], **{name: (0, 0, value) if isinstance(previous, tuple) else value}
    )
    with pytest.raises(ValueError, match="Non-finite"):
        compare_wind_trajectories(rows, actual)


def test_servo_quantities_overflow_and_phase_brackets_cannot_disappear() -> None:
    rows = samples()
    changed = replace(
        rows[-1], actuation=replace(rows[-1].actuation, actuator_effort_n=19)
    )
    report = compare_wind_trajectories(rows, [rows[0], changed])
    assert report.first_divergence.field == "actuation.actuator_effort_n"
    assert report.max_abs_differences["actuator_effort_n"] > 0
    with pytest.raises(ValueError, match="difference"):
        compare_wind_trajectories(
            [replace(rows[-1], native_wind_force_world_n=(1e308, 0, 0))],
            [replace(rows[-1], native_wind_force_world_n=(-1e308, 0, 0))],
        )
    next_row = replace(
        rows[-1],
        actuation=replace(
            rows[-1].actuation,
            step_index=2,
            time_s=0.004,
            command_time_s=0.002,
            actuator_time_s=0.002,
            tension_time_s=0.002,
        ),
        wind_time_s=0.002,
        native_wind_time_s=0.002,
        application_point_time_s=0.002,
    )
    baseline = [rows[-1], replace(next_row, wind_phase="after-gust")]
    comparison = compare_wind_trajectories(baseline, [rows[-1], next_row])
    assert comparison.first_divergence.field == "wind_phase"
    assert not comparison.transition_brackets_match


def test_probe_requires_original_valid_config_and_remaining_budget() -> None:
    config = WindConfig(ActuationConfig(steps=40))
    assert WindProbeConfig(config, 0, "divergent").scene is config
    for k in (-1, 40):
        with pytest.raises(ValueError):
            WindProbeConfig(config, k)
    with pytest.raises(TypeError):
        WindProbeConfig(config, True)
    with pytest.raises(TypeError):
        WindProbeConfig(None, 1)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        WindProbeConfig(config, 1, "invalid")  # type: ignore[arg-type]
