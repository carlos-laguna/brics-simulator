"""Exact replay and restored continuation of complete bounded S0 observations."""

from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Any, Literal

from brics._probe_progress import _progress
from brics._trajectory import _compare_nested
from brics.examples.pendulum import _validate_steps
from brics.examples.safety import _probe_trajectories, safety_reference
from brics.restoration import RestorationEvidence, _measure_restoration
from brics.safety import SafetyConfig, SafetySample


@dataclass(frozen=True, slots=True)
class SafetyProbeConfig:
    """Original physical/S0 declarations, absolute capture and destination history.

    Attributes:
        scene: Original immutable configuration and total budget.
        snapshot_step: Completed boundary, including zero and the final boundary.
        destination: Fresh or a request for a private diagnostic drive.
            Divergence requires an original budget of at least one physics step.
    """

    scene: SafetyConfig = field(default_factory=safety_reference)
    snapshot_step: int = 750
    destination: Literal["fresh", "divergent"] = "fresh"

    def __post_init__(self) -> None:
        if not isinstance(self.scene, SafetyConfig):
            raise TypeError("scene must be a SafetyConfig")
        _validate_steps(self.snapshot_step, self.scene.contact.wind.actuation.steps)
        if self.destination not in ("fresh", "divergent"):
            raise ValueError("destination must be fresh or divergent")
        if (
            self.destination == "divergent"
            and not self.scene.contact.wind.actuation.steps
        ):
            raise ValueError("divergent history requires at least one physics step")


@dataclass(frozen=True, slots=True)
class SafetyDivergence:
    """First differing nested field and both full absolute observations/history."""

    field: str
    reference_sample: SafetySample
    candidate_sample: SafetySample


@dataclass(frozen=True, slots=True)
class SafetyComparison:
    """Exact numerical comparison, with variable-length leaves and finite checks.

    Maxima have the units of the named public leaf. Discrete labels, availability,
    counts and missing leaves are differences. Signed zero compares equal. No
    physical/geometric tolerance is used, and no cross-environment claim is made.
    """

    sample_count: int
    max_abs_differences: dict[str, float]
    discrete_difference_count: int
    first_divergence: SafetyDivergence | None

    @property
    def identical(self) -> bool:
        """Whether all finite physical and evaluator quantities agree exactly."""
        return self.first_divergence is None


def compare_safety_trajectories(
    reference: Sequence[SafetySample], candidate: Sequence[SafetySample]
) -> SafetyComparison:
    """Compare entire observations, including prefix-derived events and exposure.

    This reads the saved margins, assessments and earlier witnesses without
    stepping a world or reprocessing a boundary. Integer-valued measurements
    contribute to maxima. IDs and counts are discrete.

    Each sequence starts at any non-negative integer step and advances by one.
    Different starts and finite clock changes are reported without rebasing.
    This checks neither the original timestep nor the intended episode budget.
    Compare finite int or float measurements exactly, including signed-zero
    equality. Flags require bool, indices require int and only optional fields
    accept None.

    Args:
        reference: Non-empty SafetySample sequence, including a capture once.
        candidate: Equally long sequence of the same sample type in row order.

    Raises:
        TypeError: For a wrong record, field type or fixed tuple shape.
        ValueError: For empty or unequal lengths, invalid absolute step order,
            or measurements or differences outside the finite float range,
            including later rows and unmatched records.
    """
    maxima, discrete, difference = _compare_nested(
        reference, candidate, SafetySample, "contact.wind.actuation.step_index"
    )
    first = SafetyDivergence(*difference) if difference else None
    return SafetyComparison(len(reference), maxima, discrete, first)


@dataclass(frozen=True, slots=True)
class SafetyProbeReport:
    """Separate replay/restore outcomes and complete plain trajectories/provenance.

    A completed mismatch has passed=False. Invalid data or execution raises; it
    cannot become a passing comparison. Checkpoint metadata is not a serialised
    native snapshot and cannot be used for persistent restoration.

    passed concerns only equality. New probes populate restoration_evidence
    independently, including for an unexercised drive. None on a manually
    constructed older report means unknown coverage.
    """

    replay: SafetyComparison
    restore: SafetyComparison
    passed: bool
    reference_samples: tuple[SafetySample, ...]
    replay_samples: tuple[SafetySample, ...]
    restored_samples: tuple[SafetySample, ...]
    checkpoint: dict[str, Any]
    restoration_evidence: RestorationEvidence | None = None


def run_safety_probe(config: SafetyProbeConfig) -> SafetyProbeReport:
    """Run independent replay and full original-future restoration for config."""
    if not isinstance(config, SafetyProbeConfig):
        raise TypeError("config must be a SafetyProbeConfig")
    reference, replayed, restored, provenance, prior = _probe_trajectories(
        config.scene, config.snapshot_step, config.destination
    )
    progress = _progress()
    replay = progress.compare(
        "replay", compare_safety_trajectories, reference, replayed
    )
    restore = progress.compare(
        "restore",
        compare_safety_trajectories,
        reference[config.snapshot_step :],
        restored,
    )
    progress.stage = "restoration evidence"
    evidence = _measure_restoration(
        reference,
        reference[config.snapshot_step],
        prior,
        driven=config.destination == "divergent",
    )
    progress.stage = "assemble report"
    return SafetyProbeReport(
        replay,
        restore,
        replay.identical and restore.identical,
        tuple(reference),
        tuple(replayed),
        tuple(restored),
        provenance,
        evidence,
    )
