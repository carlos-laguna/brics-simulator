"""Exact observed replay and bounded native continuation for the actuation."""

from collections.abc import Sequence
from dataclasses import dataclass, field, fields
from itertools import pairwise
from math import isfinite
from typing import Any, Literal

from brics._comparison import _absolute_difference
from brics.examples.actuation import (
    ActuationConfig,
    ActuationSample,
    _probe_trajectories,
)


@dataclass(frozen=True, slots=True)
class ActuationProbeConfig:
    """Validated actuation probe; comparisons require exact numerical equality.

    Attributes:
        scene: Original scene configuration, including the total episode budget.
        snapshot_step: Absolute capture index, from zero through steps minus one.
        destination: Fresh construction or a diagnostic divergent destination.
            Neither selection changes the original continuation duration.
    """

    scene: ActuationConfig = field(default_factory=ActuationConfig)
    snapshot_step: int = 1250
    destination: Literal["fresh", "divergent"] = "fresh"

    def __post_init__(self) -> None:
        if not isinstance(self.scene, ActuationConfig):
            raise TypeError("scene must be an ActuationConfig")
        if isinstance(self.snapshot_step, bool) or not isinstance(
            self.snapshot_step, int
        ):
            raise TypeError("snapshot_step must be an integer")
        if not 0 <= self.snapshot_step < self.scene.steps:
            raise ValueError("snapshot_step must be from zero through steps - 1")
        if self.destination not in {"fresh", "divergent"}:
            raise ValueError("destination must be 'fresh' or 'divergent'")


@dataclass(frozen=True, slots=True)
class ActuationDivergence:
    """First differing public field, with both endpoint and force-stage clocks.

    Attributes:
        field: Sample field name; vector differences identify the whole field.
        reference_step_index: Absolute reference episode step.
        candidate_step_index: Absolute candidate episode step.
        reference_time_s: Reference endpoint time in seconds.
        candidate_time_s: Candidate endpoint time in seconds.
        reference_tension_time_s: Reference force-stage time, unavailable initially.
        candidate_tension_time_s: Candidate force-stage time, unavailable initially.
        reference_command_time_s: Reference command input-stage time, seconds.
        candidate_command_time_s: Candidate command input-stage time, seconds.
        reference_actuator_time_s: Reference actuator force time, seconds.
        candidate_actuator_time_s: Candidate actuator force time, seconds.
        reference: Plain reference field value, in the sample field's units.
        candidate: Plain candidate field value, in the sample field's units.
    """

    field: str
    reference_step_index: int
    candidate_step_index: int
    reference_time_s: float
    candidate_time_s: float
    reference_tension_time_s: float | None
    candidate_tension_time_s: float | None
    reference_command_time_s: float | None
    candidate_command_time_s: float | None
    reference_actuator_time_s: float | None
    candidate_actuator_time_s: float | None
    reference: Any
    candidate: Any


@dataclass(frozen=True, slots=True)
class ActuationComparison:
    """Plain whole-trajectory comparison, with no tolerance or bitwise claim.

    Attributes:
        sample_count: Number of aligned pairs, including the capture boundary.
        max_abs_differences: Worst component difference by numeric sample field;
            keys retain SI units. Quaternion components are dimensionless and
            sign-sensitive; equal rotations with opposite signs still differ.
            Optional force/time maxima cover pairs where both are available.
        discrete_difference_count: Number of index, label, boolean or availability mismatches.
        transition_brackets_match: Equality of geometry endpoint and command/force-stage change brackets at the recorded step resolution.
        first_divergence: First differing field in sample and declaration order.
    """

    sample_count: int
    max_abs_differences: dict[str, float]
    discrete_difference_count: int
    transition_brackets_match: bool
    first_divergence: ActuationDivergence | None

    @property
    def identical(self) -> bool:
        """Whether all public values are numerically equal (not byte comparison)."""
        return self.first_divergence is None


_NUMERIC_FIELDS = (
    "time_s",
    "position_world_m",
    "rotation_world_wxyz",
    "velocity_world_m_s",
    "angular_velocity_world_rad_s",
    "line_length_m",
    "tension_n",
    "tension_time_s",
    "anchor_position_world_m",
    "anchor_velocity_world_m_s",
    "joint_position_m",
    "joint_velocity_m_s",
    "requested_velocity_z_world_m_s",
    "applied_velocity_z_world_m_s",
    "native_input_m_s",
    "command_time_s",
    "actuator_effort_n",
    "generalised_actuation_n",
    "actuator_time_s",
    "joint_limit_force_n",
)


def _transitions(samples: Sequence[ActuationSample]) -> list[tuple[Any, ...]]:
    changes: list[tuple[Any, ...]] = []
    for first, second in pairwise(samples):
        for name, clock in (
            ("geometry_state", "time_s"),
            ("loading_state", "tension_time_s"),
            ("joint_limit_state", "actuator_time_s"),
            ("effort_saturated", "actuator_time_s"),
            ("speed_limited", "command_time_s"),
            ("schedule_index", "command_time_s"),
        ):
            a, b = getattr(first, name), getattr(second, name)
            if a is not None and b is not None and a != b:
                changes.append(
                    (name, getattr(first, clock), getattr(second, clock), a, b)
                )
    return changes


def compare_actuation_trajectories(
    reference: Sequence[ActuationSample],
    candidate: Sequence[ActuationSample],
) -> ActuationComparison:
    """Compare every public quantity, availability, clock, index and label.

    Args:
        reference: Uninterrupted full trajectory or absolute-index continuation.
        candidate: Equally sized sequence aligned by list position. Clock/index
            differences retain both original values. Each history must have
            consecutive absolute steps from its own non-negative origin.

    Returns:
        Caller-owned diagnostic data. Numerical equality includes signed-zero
        equality; this does not inspect binary representations or hidden state.

    Raises:
        TypeError: For a malformed sample step index.
        ValueError: For empty/differently sized inputs, invalid step order,
            a negative first step, non-finite quantities
            or differences on either side, including later samples.
    """
    if len(reference) != len(candidate):
        raise ValueError(
            f"Trajectory sample counts differ: {len(reference)} != {len(candidate)}"
        )
    if not reference:
        raise ValueError("Trajectory comparison needs at least one sample")
    for side, samples in (("reference", reference), ("candidate", candidate)):
        expected = None
        for index, sample in enumerate(samples):
            for name in ("step_index", "request_step_index", "schedule_index"):
                value = getattr(sample, name)
                if value is None and name != "step_index":
                    continue
                if isinstance(value, bool) or not isinstance(value, int):
                    raise TypeError(f"Invalid {side} sample {index}: {name}")
            step = sample.step_index
            if step < 0 or (expected is not None and step != expected):
                raise ValueError(
                    f"Invalid {side} sample {index}: step_index {step}, "
                    f"expected {expected if expected is not None else 'a non-negative origin'}"
                )
            expected = step + 1
            for name in _NUMERIC_FIELDS:
                value = getattr(sample, name)
                values = value if isinstance(value, tuple) else (value,)
                if any(v is not None and not isfinite(v) for v in values):
                    raise ValueError(f"Non-finite {side} sample {index}: {name}")
    worst = dict.fromkeys(_NUMERIC_FIELDS, 0.0)
    discrete = 0
    first_difference = None
    for left, right in zip(reference, candidate, strict=True):
        for item in fields(ActuationSample):
            name = item.name
            first, second = getattr(left, name), getattr(right, name)
            if name in worst and first is not None and second is not None:
                pairs = (
                    zip(first, second, strict=True)
                    if isinstance(first, tuple)
                    else [(first, second)]
                )
                for a, b in pairs:
                    worst[name] = max(worst[name], _absolute_difference(a, b))
            elif first != second:
                discrete += 1
            if first != second and first_difference is None:
                first_difference = ActuationDivergence(
                    name,
                    left.step_index,
                    right.step_index,
                    left.time_s,
                    right.time_s,
                    left.tension_time_s,
                    right.tension_time_s,
                    left.command_time_s,
                    right.command_time_s,
                    left.actuator_time_s,
                    right.actuator_time_s,
                    first,
                    second,
                )
    return ActuationComparison(
        len(reference),
        worst,
        discrete,
        _transitions(reference) == _transitions(candidate),
        first_difference,
    )


@dataclass(frozen=True, slots=True)
class ActuationProbeReport:
    """Separate replay/restore outcomes and plain raw evidence for auditing.

    Attributes:
        replay: Comparison of independently constructed full episodes.
        restore: Comparison from capture through the original final step.
        passed: Both comparisons have exact numerical equality.
        reference_samples: Uninterrupted original episode, including step zero.
        replay_samples: Independent repeated episode.
        restored_samples: Continuation including its captured boundary.
        checkpoint: Scene-owned compatibility, capture and lifetime provenance;
            this dictionary contains no native state or checkpoint dump.
    """

    replay: ActuationComparison
    restore: ActuationComparison
    passed: bool
    reference_samples: tuple[ActuationSample, ...]
    replay_samples: tuple[ActuationSample, ...]
    restored_samples: tuple[ActuationSample, ...]
    checkpoint: dict[str, Any]


def run_actuation_probe(config: ActuationProbeConfig) -> ActuationProbeReport:
    """Run same-device replay and native restoration through the remaining budget.

    Args:
        config: Validated original scene, capture index and destination mode.

    Returns:
        A plain report with copied trajectories. A completed comparison may have
        passed=False; non-finite state and execution failures raise instead.

    Raises:
        TypeError: If config is not a ActuationProbeConfig.
        ValueError: For incompatible checkpoints or invalid comparison data.
        SimulationError: For dependency/device, capture or physical failures.
    """
    if not isinstance(config, ActuationProbeConfig):
        raise TypeError("config must be an ActuationProbeConfig")
    reference, replayed, restored, provenance = _probe_trajectories(
        config.scene, config.snapshot_step, config.destination
    )
    replay = compare_actuation_trajectories(reference, replayed)
    restore = compare_actuation_trajectories(
        reference[config.snapshot_step :], restored
    )
    return ActuationProbeReport(
        replay,
        restore,
        replay.identical and restore.identical,
        tuple(reference),
        tuple(replayed),
        tuple(restored),
        provenance,
    )
