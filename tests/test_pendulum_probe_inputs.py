"""Plain probe contracts, including late non-finite and discrete differences."""

from dataclasses import replace
from typing import Any

import pytest

from brics.examples.pendulum import PendulumConfig, PendulumSample
from brics.pendulum_probe import PendulumProbeConfig, compare_pendulum_trajectories


def _samples() -> list[PendulumSample]:
    return [
        PendulumSample(
            i,
            i * 0.002,
            (0, 0, -1.0004),
            (1, 0, 0, 0),
            (0, 0, 0),
            (0, 0, 0),
            1.0004,
            None if i == 0 else 9.81,
            None if i == 0 else (i - 1) * 0.002,
            "extended",
            None if i == 0 else "loaded",
        )
        for i in range(4)
    ]


@pytest.mark.parametrize("step", [0, 1, 39])
def test_probe_keeps_original_config_and_absolute_capture(step: int) -> None:
    scene = PendulumConfig(steps=40)
    config = PendulumProbeConfig(scene, snapshot_step=step)
    assert config.scene == scene
    assert config.snapshot_step == step


@pytest.mark.parametrize("step", [True, 1.5, "2"])
def test_capture_step_requires_an_integer(step: Any) -> None:
    with pytest.raises(TypeError, match="snapshot_step"):
        PendulumProbeConfig(PendulumConfig(steps=40), snapshot_step=step)


@pytest.mark.parametrize("step", [-1, 40, 41])
def test_probe_requires_a_remaining_continuation(step: int) -> None:
    with pytest.raises(ValueError, match="snapshot_step"):
        PendulumProbeConfig(PendulumConfig(steps=40), snapshot_step=step)


def test_probe_rejects_wrong_scene_and_destination() -> None:
    with pytest.raises(TypeError, match="PendulumConfig"):
        PendulumProbeConfig(None)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="destination"):
        PendulumProbeConfig(destination="cpu")  # type: ignore[arg-type]


def test_equal_trajectories_have_zero_differences_and_matching_brackets() -> None:
    comparison = compare_pendulum_trajectories(_samples(), _samples())
    assert comparison.identical
    assert comparison.sample_count == 4
    assert all(value == 0 for value in comparison.max_abs_differences.values())
    assert comparison.first_divergence is None
    assert comparison.transition_brackets_match


@pytest.mark.parametrize(
    "field,value",
    [
        ("position_world_m", (1e-12, 0, -1.0004)),
        ("rotation_world_wxyz", (-1, 0, 0, 0)),
        ("velocity_world_m_s", (0, 1e-12, 0)),
        ("angular_velocity_world_rad_s", (0, 0, 1e-12)),
        ("line_length_m", 1.000400000001),
        ("tension_n", 9.810000000001),
        ("tension_n", None),
        ("time_s", 0),
        ("tension_time_s", 0),
        ("step_index", 0),
        ("geometry_state", "boundary"),
        ("loading_state", "unloaded"),
    ],
)
def test_every_public_quantity_and_discrete_state_is_compared(
    field: str,
    value: Any,
) -> None:
    reference = _samples()
    candidate = reference.copy()
    candidate[-1] = replace(candidate[-1], **{field: value})
    result = compare_pendulum_trajectories(reference, candidate)
    assert not result.identical
    assert result.first_divergence is not None
    assert result.first_divergence.field == field
    assert result.first_divergence.reference_step_index == 3
    assert result.first_divergence.reference_time_s == 0.006
    assert result.first_divergence.reference_tension_time_s == 0.004
    if field in {"geometry_state", "loading_state"}:
        assert not result.transition_brackets_match


@pytest.mark.parametrize("side", ["reference", "candidate"])
@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
@pytest.mark.parametrize(
    "field",
    [
        "position_world_m",
        "rotation_world_wxyz",
        "velocity_world_m_s",
        "angular_velocity_world_rad_s",
        "line_length_m",
        "tension_n",
        "time_s",
        "tension_time_s",
    ],
)
def test_later_non_finite_samples_never_disappear_in_aggregation(
    side: str,
    value: float,
    field: str,
) -> None:
    reference, candidate = _samples(), _samples()
    samples = reference if side == "reference" else candidate
    original = getattr(samples[-1], field)
    bad = (value, *original[1:]) if isinstance(original, tuple) else value
    samples[-1] = replace(samples[-1], **{field: bad})
    with pytest.raises(ValueError, match=f"Non-finite.*{side}.*3"):
        compare_pendulum_trajectories(reference, candidate)


def test_non_finite_difference_is_rejected_even_when_inputs_are_finite() -> None:
    reference, candidate = _samples(), _samples()
    reference[-1] = replace(reference[-1], tension_n=1e308)
    candidate[-1] = replace(candidate[-1], tension_n=-1e308)
    with pytest.raises(ValueError, match="Non-finite.*difference"):
        compare_pendulum_trajectories(reference, candidate)


def test_empty_and_unaligned_counts_are_rejected() -> None:
    with pytest.raises(ValueError, match="at least one"):
        compare_pendulum_trajectories([], [])
    with pytest.raises(ValueError, match="counts differ"):
        compare_pendulum_trajectories(_samples(), _samples()[:-1])


@pytest.mark.parametrize("value", [float("nan"), float("inf"), True])
def test_invalid_step_indices_cannot_masquerade_as_equal_samples(value: Any) -> None:
    samples = _samples()
    samples[1] = replace(samples[1], step_index=value)
    with pytest.raises(TypeError, match="step_index"):
        compare_pendulum_trajectories(samples, samples)
