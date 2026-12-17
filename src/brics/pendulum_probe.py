"""Exact observed replay and bounded native continuation for the suspension."""

from collections.abc import Sequence
from dataclasses import dataclass, field, fields
from itertools import pairwise
from math import isfinite
from typing import Any, Literal

from brics._comparison import _absolute_difference
from brics._probe_progress import _progress
from brics.examples.pendulum import PendulumConfig, PendulumSample, _probe_trajectories


@dataclass(frozen=True, slots=True)
class PendulumProbeConfig:
    """Validated suspension probe; comparisons require exact numerical equality.

    Attributes:
        scene: Original scene configuration, including the total episode budget.
        snapshot_step: Absolute capture index, from zero through steps minus one.
        destination: Fresh construction or a diagnostic divergent destination.
            Neither selection changes the original continuation duration.
    """

    scene: PendulumConfig = field(default_factory=PendulumConfig)
    snapshot_step: int = 1500
    destination: Literal["fresh", "divergent"] = "fresh"

    def __post_init__(self) -> None:
        if not isinstance(self.scene, PendulumConfig):
            raise TypeError("scene must be a PendulumConfig")
        if isinstance(self.snapshot_step, bool) or not isinstance(
            self.snapshot_step, int
        ):
            raise TypeError("snapshot_step must be an integer")
        if not 0 <= self.snapshot_step < self.scene.steps:
            raise ValueError("snapshot_step must be from zero through steps - 1")
        if self.destination not in {"fresh", "divergent"}:
            raise ValueError("destination must be 'fresh' or 'divergent'")


@dataclass(frozen=True, slots=True)
class PendulumDivergence:
    """First differing public field, with both endpoint and force-stage clocks.

    Attributes:
        field: Sample field name; vector differences identify the whole field.
        reference_step_index: Absolute reference episode step.
        candidate_step_index: Absolute candidate episode step.
        reference_time_s: Reference endpoint time in seconds.
        candidate_time_s: Candidate endpoint time in seconds.
        reference_tension_time_s: Reference force-stage time, unavailable initially.
        candidate_tension_time_s: Candidate force-stage time, unavailable initially.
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
    reference: Any
    candidate: Any


@dataclass(frozen=True, slots=True)
class PendulumComparison:
    """Plain whole-trajectory comparison, with no tolerance or bitwise claim.

    Attributes:
        sample_count: Number of aligned pairs, including the capture boundary.
        max_abs_differences: Worst component difference by numeric sample field;
            keys retain SI units. Quaternion components are dimensionless and
            sign-sensitive; equal rotations with opposite signs still differ.
            Optional force/time maxima cover pairs where both are available.
        discrete_difference_count: Number of index, label or availability mismatches.
        transition_brackets_match: Equality of geometry endpoint and available
            loading force-stage change brackets at the recorded step resolution.
        first_divergence: First differing field in sample and declaration order.
    """

    sample_count: int
    max_abs_differences: dict[str, float]
    discrete_difference_count: int
    transition_brackets_match: bool
    first_divergence: PendulumDivergence | None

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
)


def _transitions(samples: Sequence[PendulumSample]) -> list[tuple[Any, ...]]:
    changes: list[tuple[Any, ...]] = []
    for first, second in pairwise(samples):
        if first.geometry_state != second.geometry_state:
            changes.append(
                (
                    "geometry",
                    first.time_s,
                    second.time_s,
                    first.geometry_state,
                    second.geometry_state,
                )
            )
        if (
            first.loading_state is not None
            and second.loading_state is not None
            and first.loading_state != second.loading_state
        ):
            changes.append(
                (
                    "loading",
                    first.tension_time_s,
                    second.tension_time_s,
                    first.loading_state,
                    second.loading_state,
                )
            )
    return changes


def compare_pendulum_trajectories(
    reference: Sequence[PendulumSample],
    candidate: Sequence[PendulumSample],
) -> PendulumComparison:
    """Compare every public quantity, availability, clock, index and label.

    Args:
        reference: Uninterrupted full trajectory or absolute-index continuation.
        candidate: Equally sized sequence aligned by list position. Clock/index
            errors are reported as differences; clocks are never rebased.

    Returns:
        Caller-owned diagnostic data. Numerical equality includes signed-zero
        equality; this does not inspect binary representations or hidden state.

    Raises:
        TypeError: For a malformed sample step index.
        ValueError: For empty/differently sized inputs or non-finite quantities
            or differences on either side, including later samples.
    """
    if len(reference) != len(candidate):
        raise ValueError(
            f"Trajectory sample counts differ: {len(reference)} != {len(candidate)}"
        )
    if not reference:
        raise ValueError("Trajectory comparison needs at least one sample")
    for side, samples in (("reference", reference), ("candidate", candidate)):
        for index, sample in enumerate(samples):
            if isinstance(sample.step_index, bool) or not isinstance(
                sample.step_index, int
            ):
                raise TypeError(f"Invalid {side} sample {index}: step_index")
            for name in _NUMERIC_FIELDS:
                value = getattr(sample, name)
                values = value if isinstance(value, tuple) else (value,)
                if any(v is not None and not isfinite(v) for v in values):
                    raise ValueError(f"Non-finite {side} sample {index}: {name}")
    worst = dict.fromkeys(_NUMERIC_FIELDS, 0.0)
    discrete = 0
    first_difference = None
    for left, right in zip(reference, candidate, strict=True):
        for item in fields(PendulumSample):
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
                first_difference = PendulumDivergence(
                    name,
                    left.step_index,
                    right.step_index,
                    left.time_s,
                    right.time_s,
                    left.tension_time_s,
                    right.tension_time_s,
                    first,
                    second,
                )
    return PendulumComparison(
        len(reference),
        worst,
        discrete,
        _transitions(reference) == _transitions(candidate),
        first_difference,
    )


@dataclass(frozen=True, slots=True)
class PendulumProbeReport:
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

    replay: PendulumComparison
    restore: PendulumComparison
    passed: bool
    reference_samples: tuple[PendulumSample, ...]
    replay_samples: tuple[PendulumSample, ...]
    restored_samples: tuple[PendulumSample, ...]
    checkpoint: dict[str, Any]


def run_pendulum_probe(config: PendulumProbeConfig) -> PendulumProbeReport:
    """Run same-device replay and native restoration through the remaining budget.

    Args:
        config: Validated original scene, capture index and destination mode.

    Returns:
        A plain report with copied trajectories. A completed comparison may have
        passed=False; non-finite state and execution failures raise instead.

    Raises:
        TypeError: If config is not a PendulumProbeConfig.
        ValueError: For incompatible checkpoints or invalid comparison data.
        SimulationError: For dependency/device, capture or physical failures.
    """
    if not isinstance(config, PendulumProbeConfig):
        raise TypeError("config must be a PendulumProbeConfig")
    reference, replayed, restored, provenance = _probe_trajectories(
        config.scene, config.snapshot_step, config.destination
    )
    progress = _progress()
    replay = progress.compare(
        "replay", compare_pendulum_trajectories, reference, replayed
    )
    restore = progress.compare(
        "restore",
        compare_pendulum_trajectories,
        reference[config.snapshot_step :],
        restored,
    )
    return PendulumProbeReport(
        replay,
        restore,
        replay.identical and restore.identical,
        tuple(reference),
        tuple(replayed),
        tuple(restored),
        provenance,
    )
