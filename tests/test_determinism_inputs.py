"""Check probe inputs and trajectory comparison without simulation dependencies."""

import pytest

from brics.determinism import (
    DeterminismProbeConfig,
    compare_trajectories,
    run_determinism_probe,
)
from brics.examples.free_fall import FreeFallConfig, FreeFallSample


def test_default_configuration_is_valid() -> None:
    config = DeterminismProbeConfig()
    assert 1 <= config.snapshot_step < config.steps
    assert config.tolerance == 0.0


@pytest.mark.parametrize("steps", [0, 1])
def test_probe_needs_steps_on_both_sides_of_the_snapshot(steps: int) -> None:
    with pytest.raises(ValueError, match="steps"):
        DeterminismProbeConfig(steps=steps, snapshot_step=1)


@pytest.mark.parametrize("snapshot_step", [0, -1, 40, 41])
def test_snapshot_step_must_be_strictly_inside_the_run(snapshot_step: int) -> None:
    with pytest.raises(ValueError, match="snapshot_step"):
        DeterminismProbeConfig(steps=40, snapshot_step=snapshot_step)


@pytest.mark.parametrize("snapshot_step", [True, 1.0, "1", None])
def test_snapshot_step_must_be_an_integer(snapshot_step: object) -> None:
    with pytest.raises(TypeError, match="snapshot_step"):
        DeterminismProbeConfig(snapshot_step=snapshot_step)  # type: ignore[arg-type]


@pytest.mark.parametrize("tolerance", [-1e-9, float("nan"), float("inf")])
def test_tolerance_must_be_finite_and_non_negative(tolerance: float) -> None:
    with pytest.raises(ValueError, match="tolerance"):
        DeterminismProbeConfig(tolerance=tolerance)


@pytest.mark.parametrize("device", ["", "cuda", "automatic"])
def test_device_must_be_explicit(device: str) -> None:
    with pytest.raises(ValueError, match="cpu.*cuda"):
        DeterminismProbeConfig(device=device)


def test_time_step_must_be_positive_and_finite() -> None:
    with pytest.raises(ValueError, match="time_step_s"):
        DeterminismProbeConfig(time_step_s=0.0)


def _samples(*states: tuple[float, float]) -> list[FreeFallSample]:
    return [
        FreeFallSample(time_s=index * 0.01, height_m=height, velocity_z_m_s=velocity)
        for index, (height, velocity) in enumerate(states)
    ]


def test_identical_trajectories_compare_as_identical() -> None:
    reference = _samples((1.0, 0.0), (0.999, -0.0981))
    comparison = compare_trajectories(reference, list(reference))
    assert comparison.sample_count == 2
    assert comparison.max_abs_height_difference_m == 0.0
    assert comparison.max_abs_velocity_difference_m_s == 0.0
    assert comparison.identical
    assert comparison.within(0.0)


def test_differences_are_tracked_per_field_against_the_tolerance() -> None:
    reference = _samples((1.0, 0.0), (0.999, -0.0981))
    candidate = _samples((1.0, 0.0), (0.999 + 1e-6, -0.0981 - 2e-6))
    comparison = compare_trajectories(reference, candidate)
    assert comparison.max_abs_height_difference_m == pytest.approx(1e-6, rel=1e-6)
    assert comparison.max_abs_velocity_difference_m_s == pytest.approx(2e-6, rel=1e-6)
    assert not comparison.identical
    assert comparison.within(2.1e-6)
    assert not comparison.within(1e-6)
    assert not comparison.within(0.0)


def test_time_labels_are_host_bookkeeping_and_not_compared() -> None:
    # Restored continuations restart their clock; the physical state decides.
    reference = [FreeFallSample(time_s=0.2, height_m=0.8, velocity_z_m_s=-1.9)]
    candidate = [FreeFallSample(time_s=0.0, height_m=0.8, velocity_z_m_s=-1.9)]
    assert compare_trajectories(reference, candidate).identical


def test_mismatched_sample_counts_are_rejected() -> None:
    reference = _samples((1.0, 0.0), (0.999, -0.0981))
    with pytest.raises(ValueError, match="sample count"):
        compare_trajectories(reference, reference[:1])


def test_empty_trajectories_are_rejected() -> None:
    with pytest.raises(ValueError, match="at least one sample"):
        compare_trajectories([], [])


@pytest.mark.parametrize("field", ["height_m", "velocity_z_m_s"])
@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize("side", ["reference", "candidate"])
def test_invalid_later_samples_cannot_report_identical_trajectories(
    field: str, value: float, side: str
) -> None:
    from dataclasses import replace

    reference = _samples((1.0, 0.0), (0.9, -1.0))
    candidate = list(reference)
    target = reference if side == "reference" else candidate
    target[1] = replace(target[1], **{field: value})
    with pytest.raises(ValueError, match="finite.*sample 1"):
        compare_trajectories(reference, candidate)


def test_probe_rejects_wrong_configuration_before_running_physics() -> None:
    with pytest.raises(TypeError, match="DeterminismProbeConfig"):
        run_determinism_probe(FreeFallConfig(steps=0))  # type: ignore[arg-type]


def test_finite_operands_with_overflowing_difference_are_rejected() -> None:
    with pytest.raises(ValueError, match="Non-finite.*difference"):
        compare_trajectories(_samples((1e308, 0)), _samples((-1e308, 0)))
