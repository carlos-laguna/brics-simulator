"""Determinism probe for the free-fall reference scene: replay and restore checks.

The validation guide requires this probe before any paired-comparison claim on a
scene. Batch invariance is not applicable here because the scenario has no
parallel execution; it joins the probe with the first batched scene.
"""

from collections.abc import Sequence
from dataclasses import asdict, dataclass, replace
from math import isfinite

from brics._comparison import _absolute_difference
from brics._probe_progress import _progress
from brics._validation import _real_float
from brics.examples.free_fall import FreeFallConfig, FreeFallSample, simulate_free_fall


@dataclass(frozen=True, slots=True)
class DeterminismProbeConfig:
    """Validated probe inputs for the free-fall scene.

    The probe runs the free-fall reference with its default physical inputs;
    only execution-relevant settings are configurable. Validation does not
    import the engine. The time step and tolerance are stored as plain floats;
    booleans are rejected.

    Attributes:
        time_step_s: Finite, strictly positive physics step in seconds.
        steps: Integer number of physics steps, at least two so the snapshot
            has completed steps on both sides.
        snapshot_step: Integer step index at which the restore check captures
            state; strictly between zero and steps. Booleans are rejected.
        tolerance: Finite, non-negative worst-case difference accepted per
            compared quantity, in its own SI unit. Zero demands exact equality.
        device: Explicit ``cpu`` or ``cuda:N`` device name, never auto-selected.

    Raises:
        TypeError: If steps or snapshot_step is not an integer or is a boolean.
        ValueError: If a value violates the constraints above.
    """

    time_step_s: float = 0.01
    steps: int = 40
    snapshot_step: int = 20
    tolerance: float = 0.0
    device: str = "cuda:0"

    def __post_init__(self) -> None:
        # Reuse the free-fall contract for the step count, time step and device.
        scenario = FreeFallConfig(
            time_step_s=self.time_step_s, steps=self.steps, device=self.device
        )
        object.__setattr__(self, "time_step_s", scenario.time_step_s)
        object.__setattr__(self, "tolerance", _real_float(self.tolerance, "tolerance"))
        if self.steps < 2:
            raise ValueError("steps must be at least 2 to snapshot mid-episode")
        if isinstance(self.snapshot_step, bool) or not isinstance(
            self.snapshot_step, int
        ):
            raise TypeError("snapshot_step must be an integer")
        if not 1 <= self.snapshot_step < self.steps:
            raise ValueError("snapshot_step must be between 1 and steps - 1")
        if not isfinite(self.tolerance) or self.tolerance < 0:
            raise ValueError("tolerance must be finite and non-negative")


@dataclass(frozen=True, slots=True)
class TrajectoryComparison:
    """Worst-case physical-state differences between two aligned trajectories.

    Time labels are host bookkeeping derived from the step index, not solver
    output, and are deliberately not compared: a restored continuation restarts
    its clock while reproducing the physical state.

    Attributes:
        sample_count: Number of aligned sample pairs compared.
        max_abs_height_difference_m: Largest absolute height difference.
        max_abs_velocity_difference_m_s: Largest absolute velocity difference.
    """

    sample_count: int
    max_abs_height_difference_m: float
    max_abs_velocity_difference_m_s: float

    @property
    def identical(self) -> bool:
        """True when every compared quantity is exactly equal."""
        return (
            self.max_abs_height_difference_m == 0.0
            and self.max_abs_velocity_difference_m_s == 0.0
        )

    def within(self, tolerance: float) -> bool:
        """Return True when both worst-case differences are at most tolerance."""
        return (
            self.max_abs_height_difference_m <= tolerance
            and self.max_abs_velocity_difference_m_s <= tolerance
        )


def compare_trajectories(
    reference: Sequence[FreeFallSample], candidate: Sequence[FreeFallSample]
) -> TrajectoryComparison:
    """Compare two sample sequences and return their worst-case differences.

    Args:
        reference: Samples from the uninterrupted or first run.
        candidate: Samples to compare, aligned index by index.

    Returns:
        The per-field worst-case absolute differences over all aligned pairs.

    Raises:
        ValueError: If the sequences are empty, their lengths differ, or a compared
            height or velocity is non-finite.
    """
    if len(reference) != len(candidate):
        raise ValueError(
            f"Trajectory sample counts differ: {len(reference)} != {len(candidate)}"
        )
    if not reference:
        raise ValueError("Trajectory comparison needs at least one sample")
    for name, samples in (("reference", reference), ("candidate", candidate)):
        for index, sample in enumerate(samples):
            if not isfinite(sample.height_m) or not isfinite(sample.velocity_z_m_s):
                raise ValueError(f"Non-finite physical state in {name} sample {index}")
    return TrajectoryComparison(
        sample_count=len(reference),
        max_abs_height_difference_m=max(
            _absolute_difference(first.height_m, second.height_m)
            for first, second in zip(reference, candidate, strict=True)
        ),
        max_abs_velocity_difference_m_s=max(
            _absolute_difference(first.velocity_z_m_s, second.velocity_z_m_s)
            for first, second in zip(reference, candidate, strict=True)
        ),
    )


@dataclass(frozen=True, slots=True)
class DeterminismProbeReport:
    """Outcome of the replay and restore checks against one tolerance.

    Attributes:
        replay: Comparison of two complete runs with identical inputs.
        restore: Comparison of the uninterrupted run from the snapshot onwards
            against a continuation restarted from the recorded snapshot state.
        passed: True when both comparisons are within the configured tolerance.
    """

    replay: TrajectoryComparison
    restore: TrajectoryComparison
    passed: bool


def run_determinism_probe(config: DeterminismProbeConfig) -> DeterminismProbeReport:
    """Run the replay and restore checks for the free-fall scene.

    Replay executes the same run twice and compares every sample. Restore
    rebuilds the scene from the recorded state at ``snapshot_step`` and
    compares the continuation against the uninterrupted run. Reconstruction uses
    height and vertical velocity because no other motion is excited here. Exact
    agreement is evidence for the tested continuations, not proof that every
    engine field has been restored. A scene with hidden solver or contact state
    needs a separate completeness assessment and an engine-level snapshot.

    Args:
        config: Validated probe settings; the free-fall physical inputs keep
            their reference defaults.

    Returns:
        The two comparisons and whether both lie within config.tolerance.

    Raises:
        TypeError: If config is not a DeterminismProbeConfig.
        SimulationError: If the engine, device or a finite state is unavailable,
            exactly as for the underlying free-fall runs.
    """
    if not isinstance(config, DeterminismProbeConfig):
        raise TypeError("config must be a DeterminismProbeConfig")
    scenario = FreeFallConfig(
        time_step_s=config.time_step_s, steps=config.steps, device=config.device
    )
    progress = _progress()

    def simulate(role: str, inputs: FreeFallConfig) -> list[FreeFallSample]:
        progress.simulation_role = role
        progress.stage = f"{role} simulation"
        rows = simulate_free_fall(**asdict(inputs))
        progress.observed(role, 0, len(rows) - 1)
        return rows

    reference = simulate("reference", scenario)
    repeated = simulate("replay", scenario)
    replay = progress.compare("replay", compare_trajectories, reference, repeated)

    progress.stage = "select sample"
    snapshot = reference[config.snapshot_step]
    progress.selected_step = config.snapshot_step
    progress.stage = "reconstruction"
    continuation = replace(
        scenario,
        initial_height_m=snapshot.height_m,
        initial_velocity_z_m_s=snapshot.velocity_z_m_s,
        steps=config.steps - config.snapshot_step,
    )
    restored = simulate("restored", continuation)
    restore = progress.compare(
        "restore", compare_trajectories, reference[config.snapshot_step :], restored
    )

    return DeterminismProbeReport(
        replay=replay,
        restore=restore,
        passed=replay.within(config.tolerance) and restore.within(config.tolerance),
    )
