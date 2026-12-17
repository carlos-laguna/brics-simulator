"""Exact, finite comparisons of complete receiving-fixture continuations."""

from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Any, Literal

from brics._probe_progress import _progress
from brics._trajectory import _compare_nested
from brics.actuation_probe import _transitions
from brics.examples.contact import (
    ContactConfig,
    ContactSample,
    _probe_trajectories,
    contact_reference,
)
from brics.examples.pendulum import _validate_steps
from brics.restoration import RestorationEvidence, _measure_restoration
from brics.wind_probe import _wind_transitions


@dataclass(frozen=True, slots=True)
class ContactProbeConfig:
    """Original scene, completed capture boundary and destination diagnostic.

    Attributes:
        scene: Immutable original geometry, force/command profiles and budget.
        snapshot_step: Absolute boundary with at least one remaining interval.
        destination: Fresh or a request for a private diagnostic drive.
    """

    scene: ContactConfig = field(default_factory=contact_reference)
    snapshot_step: int = 750
    destination: Literal["fresh", "divergent"] = "fresh"

    def __post_init__(self) -> None:
        if not isinstance(self.scene, ContactConfig):
            raise TypeError("scene must be a ContactConfig")
        _validate_steps(self.snapshot_step, self.scene.wind.actuation.steps - 1)
        if self.destination not in ("fresh", "divergent"):
            raise ValueError("destination must be fresh or divergent")


@dataclass(frozen=True, slots=True)
class ContactDivergence:
    """First differing nested field and both complete rows, with all clocks."""

    field: str
    reference_sample: ContactSample
    candidate_sample: ContactSample


@dataclass(frozen=True, slots=True)
class ContactComparison:
    """Whole-trajectory exactness and unit-labelled per-leaf maximum differences.

    Variable-length raw/contact/event tuples retain their indices. Missing leaves,
    labels, indices and availability count as discrete differences. Signed zeros
    compare equal. This is numerical equality, not bitwise or portable identity.
    """

    sample_count: int
    max_abs_differences: dict[str, float]
    discrete_difference_count: int
    transition_brackets_match: bool
    first_divergence: ContactDivergence | None

    @property
    def identical(self) -> bool:
        """Whether every finite public value agrees exactly."""
        return self.first_divergence is None


def compare_contact_trajectories(
    reference: Sequence[ContactSample], candidate: Sequence[ContactSample]
) -> ContactComparison:
    """Compare every recorded quantity without using physical contact tolerances.

    Unavailable and empty contact stages differ. Ordered points and event
    witnesses keep their tuple indices, including earlier loading history.
    Integer-valued measurements contribute to maxima. IDs and counts are discrete.

    Each sequence starts at any non-negative integer step and advances by one.
    Different starts and finite clock changes are reported without rebasing.
    This checks neither the original timestep nor the intended episode budget.
    Compare finite int or float measurements exactly, including signed-zero
    equality. Flags require bool, indices require int and only optional fields
    accept None.

    Args:
        reference: Non-empty ContactSample sequence, including a capture once.
        candidate: Equally long sequence of the same sample type in row order.

    Raises:
        TypeError: For a wrong record, field type or fixed tuple shape.
        ValueError: For empty or unequal lengths, invalid absolute step order,
            or measurements or differences outside the finite float range,
            including later rows and unmatched records.
    """
    maxima, discrete, difference = _compare_nested(
        reference, candidate, ContactSample, "wind.actuation.step_index"
    )
    first = ContactDivergence(*difference) if difference else None
    brackets_match = (
        _transitions(s.wind.actuation for s in reference)
        == _transitions(s.wind.actuation for s in candidate)
        and _wind_transitions(s.wind for s in reference)
        == _wind_transitions(s.wind for s in candidate)
        and all(
            _event_brackets(a) == _event_brackets(b)
            for a, b in zip(reference, candidate, strict=True)
        )
    )
    return ContactComparison(len(reference), maxima, discrete, brackets_match, first)


def _event_brackets(row: ContactSample) -> list[tuple[Any, ...]]:
    return [
        (e.surface, e.onset_bracket_s, e.removal_bracket_s, e.is_open)
        for e in row.events
    ]


@dataclass(frozen=True, slots=True)
class ContactProbeReport:
    """Separate replay/restore comparisons and plain physics-rate evidence.

    A completed mismatch has passed=False; invalid data or execution raises. The
    checkpoint dictionary contains provenance/history, never a persistent snapshot.

    passed concerns only equality. New probes populate restoration_evidence
    independently, including for an unexercised drive. None on a manually
    constructed older report means unknown coverage.
    """

    replay: ContactComparison
    restore: ContactComparison
    passed: bool
    reference_samples: tuple[ContactSample, ...]
    replay_samples: tuple[ContactSample, ...]
    restored_samples: tuple[ContactSample, ...]
    checkpoint: dict[str, Any]
    restoration_evidence: RestorationEvidence | None = None


def run_contact_probe(config: ContactProbeConfig) -> ContactProbeReport:
    """Run independent replay and complete original-future restoration.

    Args:
        config: Validated original scene, capture point and destination choice.
    """
    if not isinstance(config, ContactProbeConfig):
        raise TypeError("config must be a ContactProbeConfig")
    reference, replayed, restored, provenance, prior = _probe_trajectories(
        config.scene, config.snapshot_step, config.destination
    )
    progress = _progress()
    replay = progress.compare(
        "replay", compare_contact_trajectories, reference, replayed
    )
    restore = progress.compare(
        "restore",
        compare_contact_trajectories,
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
    return ContactProbeReport(
        replay,
        restore,
        replay.identical and restore.identical,
        tuple(reference),
        tuple(replayed),
        tuple(restored),
        provenance,
        evidence,
    )
