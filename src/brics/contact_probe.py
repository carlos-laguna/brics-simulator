"""Exact, finite comparisons of complete receiving-fixture continuations."""

from collections.abc import Sequence
from dataclasses import asdict, dataclass, field
from typing import Any, Literal

from brics._comparison import _absolute_difference
from brics.examples.contact import (
    ContactConfig,
    ContactSample,
    _check_finite,
    _probe_trajectories,
    contact_reference,
)
from brics.examples.pendulum import _validate_steps
from brics.restoration import RestorationEvidence, _measure_restoration
from brics.wind_probe import compare_wind_trajectories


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


def _leaves(value: Any, path: str = "") -> dict[str, Any]:
    if isinstance(value, dict):
        result = {}
        for name, item in value.items():
            result.update(_leaves(item, f"{path}.{name}" if path else name))
        return result
    if isinstance(value, (tuple, list)):
        result = {f"{path}.count": len(value)}
        for i, item in enumerate(value):
            result.update(_leaves(item, f"{path}[{i}]"))
        return result
    return {path: value}


def compare_contact_trajectories(
    reference: Sequence[ContactSample], candidate: Sequence[ContactSample]
) -> ContactComparison:
    """Compare every recorded quantity without using physical contact tolerances.

    Args:
        reference: Non-empty complete episode or absolute suffix.
        candidate: Equal-length corresponding rows; no rebasing or resampling.

    Raises:
        ValueError: For empty/unequal trajectories, non-finite leaves on either side,
            including unmatched raw contacts, or subtraction overflow in later rows.
        TypeError: For malformed absolute step indices.
    """
    if not reference or len(reference) != len(candidate):
        raise ValueError("Contact trajectories must be non-empty and equal length")
    wind = compare_wind_trajectories(
        [s.wind for s in reference], [s.wind for s in candidate]
    )
    for side, rows in (("reference", reference), ("candidate", candidate)):
        for i, row in enumerate(rows):
            _check_finite(asdict(row), f"{side}[{i}]")
    maxima: dict[str, float] = {}
    discrete = 0
    first = None
    brackets_match = wind.transition_brackets_match
    missing = object()
    for a, b in zip(reference, candidate, strict=True):
        left, right = _leaves(asdict(a)), _leaves(asdict(b))
        for name in dict.fromkeys((*left, *right)):
            x, y = left.get(name, missing), right.get(name, missing)
            if (
                isinstance(x, (int, float))
                and not isinstance(x, bool)
                and isinstance(y, (int, float))
                and not isinstance(y, bool)
                and (isinstance(x, float) or isinstance(y, float))
            ):
                maxima[name] = max(maxima.get(name, 0.0), _absolute_difference(x, y))
            elif x != y:
                discrete += 1
            if x != y and first is None:
                first = ContactDivergence(name, a, b)
        brackets_match &= [
            (e.surface, e.onset_bracket_s, e.removal_bracket_s, e.is_open)
            for e in a.events
        ] == [
            (e.surface, e.onset_bracket_s, e.removal_bracket_s, e.is_open)
            for e in b.events
        ]
    return ContactComparison(len(reference), maxima, discrete, brackets_match, first)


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
    replay = compare_contact_trajectories(reference, replayed)
    restore = compare_contact_trajectories(reference[config.snapshot_step :], restored)
    return ContactProbeReport(
        replay,
        restore,
        replay.identical and restore.identical,
        tuple(reference),
        tuple(replayed),
        tuple(restored),
        provenance,
        _measure_restoration(
            reference,
            reference[config.snapshot_step],
            prior,
            driven=config.destination == "divergent",
        ),
    )
