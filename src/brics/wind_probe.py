"""Finite exact replay and full native continuation comparisons for prescribed wind."""

from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field, fields
from itertools import pairwise
from typing import Any, Literal

from brics._probe_progress import _progress
from brics._trajectory import _measurement_difference, _validate_trajectories
from brics.actuation_probe import _compare_actuation
from brics.examples.wind import WindConfig, WindSample, _probe_trajectories


@dataclass(frozen=True, slots=True)
class WindProbeConfig:
    """Original scene and capture point for exact same-environment comparisons.

    Attributes:
        scene: Immutable wind/servo configuration and original episode budget.
        snapshot_step: Absolute completed-step capture, zero through steps minus one.
        destination: Fresh scene or a privately force/command-divergent history.
            Both restore the original future, never an alternate public schedule.
            Zero-wind initial angles outside +/-0.01 rad use command divergence
            alone, preserving the original wider zero-wind envelope.
    """

    scene: WindConfig = field(default_factory=WindConfig)
    snapshot_step: int = 1250
    destination: Literal["fresh", "divergent"] = "fresh"

    def __post_init__(self) -> None:
        if not isinstance(self.scene, WindConfig):
            raise TypeError("scene must be a WindConfig")
        if isinstance(self.snapshot_step, bool) or not isinstance(
            self.snapshot_step, int
        ):
            raise TypeError("snapshot_step must be an integer")
        if not 0 <= self.snapshot_step < self.scene.actuation.steps:
            raise ValueError("snapshot_step must be from zero through steps - 1")
        if self.destination not in {"fresh", "divergent"}:
            raise ValueError("destination must be 'fresh' or 'divergent'")


@dataclass(frozen=True, slots=True)
class WindDivergence:
    """First differing field and complete rows retaining all separate clocks.

    Attributes:
        field: Wind field or actuation.field path, identifying its declared units.
        reference_sample: Copied row with absolute endpoint, command, actuator,
            tendon, wind/native wind and application-point times and availability.
        candidate_sample: Corresponding candidate row without time rebasing.
    """

    field: str
    reference_sample: WindSample
    candidate_sample: WindSample


@dataclass(frozen=True, slots=True)
class WindComparison:
    """Whole-trajectory equality and independent per-quantity discrepancy maxima.

    Attributes:
        sample_count: Aligned row count, including the captured boundary once.
        max_abs_differences: Largest component difference for each numeric wind and
            actuation field, in its unit-labelled SI units. Quaternion components
            are dimensionless and sign-sensitive. Optional values compare only
            when available on both sides; availability is also compared.
        discrete_difference_count: Index, availability, label and boolean mismatches.
        transition_brackets_match: Equality of all servo/geometry/loading and wind
            phase brackets using their own clocks, with one-step resolution.
        first_divergence: Earliest differing row/field, including both full samples.
    """

    sample_count: int
    max_abs_differences: dict[str, float]
    discrete_difference_count: int
    transition_brackets_match: bool
    first_divergence: WindDivergence | None

    @property
    def identical(self) -> bool:
        """Exact numerical equality, including signed zero; no bitwise claim."""
        return self.first_divergence is None


_WIND_NUMERIC = tuple(
    f.name for f in fields(WindSample) if f.name not in {"actuation", "wind_phase"}
)


def _wind_transitions(samples: Iterable[WindSample]) -> list[tuple[Any, ...]]:
    return [
        (a.wind_time_s, b.wind_time_s, a.wind_phase, b.wind_phase)
        for a, b in pairwise(samples)
        if a.wind_phase is not None
        and b.wind_phase is not None
        and a.wind_phase != b.wind_phase
    ]


def compare_wind_trajectories(
    reference: Sequence[WindSample], candidate: Sequence[WindSample]
) -> WindComparison:
    """Compare complete disturbed trajectories without physical-error tolerances.

    The first differing field retains both full rows, including the preceding
    application-point, wind and actuator stages. Phase changes use wind time.

    Each sequence starts at any non-negative integer step and advances by one.
    Different starts and finite clock changes are reported without rebasing.
    This checks neither the original timestep nor the intended episode budget.
    Compare finite int or float measurements exactly, including signed-zero
    equality. Flags require bool, indices require int and only optional fields
    accept None.

    Args:
        reference: Non-empty WindSample sequence, including a capture once.
        candidate: Equally long sequence of the same sample type in row order.

    Raises:
        TypeError: For a wrong record, field type or fixed tuple shape.
        ValueError: For empty or unequal lengths, invalid absolute step order,
            or measurements or differences outside the finite float range,
            including later rows and unmatched records.
    """
    _validate_trajectories(reference, candidate, WindSample, "actuation.step_index")
    servo = _compare_actuation(
        [s.actuation for s in reference], [s.actuation for s in candidate]
    )
    maxima = {**servo.max_abs_differences, **dict.fromkeys(_WIND_NUMERIC, 0.0)}
    discrete = servo.discrete_difference_count
    first = None
    for left, right in zip(reference, candidate, strict=True):
        if first is None and left.actuation != right.actuation:
            if servo.first_divergence is None:
                raise ValueError("Inconsistent actuation comparison")
            first = WindDivergence(
                f"actuation.{servo.first_divergence.field}", left, right
            )
        for item in fields(WindSample):
            name = item.name
            if name == "actuation":
                continue
            a, b = getattr(left, name), getattr(right, name)
            if name in _WIND_NUMERIC and a is not None and b is not None:
                pairs = zip(a, b, strict=True) if isinstance(a, tuple) else [(a, b)]
                for x, y in pairs:
                    maxima[name] = max(maxima[name], _measurement_difference(x, y))
            elif a != b:
                discrete += 1
            if first is None and a != b:
                first = WindDivergence(name, left, right)
    return WindComparison(
        len(reference),
        maxima,
        discrete,
        servo.transition_brackets_match
        and _wind_transitions(reference) == _wind_transitions(candidate),
        first,
    )


@dataclass(frozen=True, slots=True)
class WindProbeReport:
    """Separate replay/restore outcomes and plain physics-rate evidence.

    Attributes:
        replay: Independently constructed complete episode comparison.
        restore: Entire remaining original episode comparison, boundary included.
        passed: Both comparisons are exactly numerically equal.
        reference_samples: Uninterrupted original full episode.
        replay_samples: Independent repeated episode.
        restored_samples: Original suffix after native restoration.
        checkpoint: Capture, profile, destination-history and compatibility facts;
            no native handles, dumped state or persistence representation.
    """

    replay: WindComparison
    restore: WindComparison
    passed: bool
    reference_samples: tuple[WindSample, ...]
    replay_samples: tuple[WindSample, ...]
    restored_samples: tuple[WindSample, ...]
    checkpoint: dict[str, Any]


def run_wind_probe(config: WindProbeConfig) -> WindProbeReport:
    """Run replay and full disturbed continuation with scene-owned stepping.

    Args:
        config: Validated original scene, absolute capture and destination choice.

    Returns:
        Plain copied evidence. A completed mismatch has passed=False; non-finite
        comparisons and execution failures raise instead of publishing success.

    Raises:
        TypeError: For an incorrect configuration or malformed observation type.
        ValueError: For incompatible snapshots or invalid comparison data.
        SimulationError: For missing runtime/device or failed physics/continuation.
    """
    if not isinstance(config, WindProbeConfig):
        raise TypeError("config must be a WindProbeConfig")
    reference, replayed, restored, provenance = _probe_trajectories(
        config.scene, config.snapshot_step, config.destination
    )
    progress = _progress()
    replay = progress.compare("replay", compare_wind_trajectories, reference, replayed)
    restore = progress.compare(
        "restore",
        compare_wind_trajectories,
        reference[config.snapshot_step :],
        restored,
    )
    return WindProbeReport(
        replay,
        restore,
        replay.identical and restore.identical,
        tuple(reference),
        tuple(replayed),
        tuple(restored),
        provenance,
    )
