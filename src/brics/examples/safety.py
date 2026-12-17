"""Scene-owned S0 measurement around the unchanged bounded receiving-tray world."""

import hashlib
import json
from dataclasses import asdict, dataclass, field, replace
from typing import Any, Literal

from brics._placement_geometry import BoxGeometry
from brics._placement_safety import PlacementGeometry, evaluate_boundary
from brics._probe_progress import _observing, _progress
from brics.examples.actuation import ActuationSample, VelocityCommand
from brics.examples.contact import (
    ContactCheckpoint,
    _check_finite,
    _ContactScene,
    _validate_contact_checkpoint,
    _vector,
    contact_reference,
)
from brics.examples.contact import backend_description as _contact_description
from brics.examples.free_fall import SimulationError
from brics.examples.pendulum import _validate_steps
from brics.examples.wind import RectangularGust
from brics.safety import (
    METRIC_VERSION,
    ExclusionZone,
    SafetyConfig,
    SafetySample,
    hazard_declarations,
)

SafetyReference = Literal["seat", "rim", "zone", "overspeed", "hold", "release"]


def safety_reference(
    reference: SafetyReference = "seat",
    *,
    device: str = "cuda:0",
    time_step_s: float = 0.002,
    steps: int | None = None,
) -> SafetyConfig:
    """Build a small deterministic S0 reference with predeclared thresholds.

    Args:
        reference: Seat/rim preserve PR 6 profiles. Overspeed lowers at -.05 m/s
            for 3 s. Zone holds with .2 N for 2 s through two static boxes. Hold
            requests rest for 2 s. Release lowers, raises at 2 s and lowers again
            at 2.2 s, with a .05 N gust on [1.4,2) s and a 4 s total budget.
        device: Explicit CPU or CUDA device, with no fallback.
        time_step_s: Exactly 1 or 2 ms, as for contact.
        steps: Optional original budget, including zero. Profiles are truncated
            at that budget; physical runtime guards remain authoritative.
    """
    if reference not in ("seat", "rim", "zone", "overspeed", "hold", "release"):
        raise ValueError("Unknown safety reference")
    physical = contact_reference(
        "rim" if reference == "rim" else "seat",
        device=device,
        time_step_s=time_step_s,
        steps=steps,
    )
    duration = {"rim": 1, "zone": 2, "hold": 2, "release": 4}.get(reference, 3)
    dt = physical.wind.actuation.time_step_s
    count = int(duration / dt) if steps is None else steps
    profile = (
        ()
        if reference in ("hold", "zone")
        else ((0, -0.05),)
        if reference == "overspeed"
        else ((0, -0.02), (2, 0.02), (2.2, -0.02))
        if reference == "release"
        else ((0, -0.02),)
    )
    commands = tuple(
        VelocityCommand(round(t / dt), v) for t, v in profile if round(t / dt) < count
    )
    servo = replace(physical.wind.actuation, steps=count, commands=commands)
    gust = None
    if reference == "release" and count > round(1.4 / dt):
        start = round(1.4 / dt)
        gust = RectangularGust(start, min(round(0.6 / dt), count - start), 0.05)
    wind = replace(
        physical.wind,
        actuation=servo,
        baseline_force_x_world_n=0.2 if reference == "zone" else 0,
        gust=gust,
    )
    result = SafetyConfig(replace(physical, wind=wind))
    if reference == "zone":
        result = replace(
            result,
            zones=(
                ExclusionZone(
                    "payload-lane", BoxGeometry((0.08, 0, -1), (0.005, 0.1, 0.1))
                ),
                ExclusionZone(
                    "rigging-lane", BoxGeometry((0.015, 0, -0.5), (0.001, 0.1, 0.05))
                ),
            ),
        )
    return result


def backend_description(config: SafetyConfig) -> dict[str, Any]:
    """Describe the configured physics and measurements before construction.

    The zone sweep rule combines the declared timestep in config with the
    native integration step copied for each completed interval. Actual steps
    and compiled payload dimensions are available in the full observations.
    """
    if not isinstance(config, SafetyConfig):
        raise TypeError("config must be a SafetyConfig")
    return {
        **_contact_description(config.contact),
        "safety": {
            "version": METRIC_VERSION,
            "hazards": [asdict(h) for h in hazard_declarations(config)],
            "thresholds": asdict(config.thresholds),
            "rigging": asdict(config.rigging),
            "zones": [asdict(z) for z in config.zones],
            "geometry": "copied compiled boxes; positive Euclidean distance, negative minimum fixed-orientation translation depth; full closed capsule rigging",
            "geometry_revision": 2,
            "geometry_arithmetic": "exact feature tests on copied input ratios; signed distance and applicable margin rounded separately to binary64; rounded witnesses can coincide",
            "numerical_geometry_qualification_m": 2e-7,
            "phase_policy": "causal-seat-top-v1; previous boundary arms full interior footprint from above; top-only native normal/region check; all rims and sides remain forbidden",
            "landing": "first active positive-load interval per pair; both bodies actual point velocities; max approaching normal and tangent with separate witnesses; no duration exposure",
            "exposure": "endpoint-left-hold/native-interval-union-v1; per hazard, never a combined risk score",
            "sweep": (
                "Conservative bounded Euler motion tube per zone interval. "
                "Use h = max(declared time_step_s, copied native_time_step_s) "
                "in seconds and R = norm(payload_geometry.half_extents_m) in metres. "
                "Motion bounds are payload (0.3 m/s + 5 rad/s * R) * h + 1e-6 m "
                "and rigging 0.3 m/s * h + 1e-6 m. "
                "Unresolved possible crossings prevent no-violation claims."
            ),
            "coverage": "full compiled payload box, straight taut measurement capsule and five fixture boxes; support, physical cable contact, attachments beyond the capsule, ground, people and undeclared geometry uncovered",
            "authority": "measurement only, after completed physical validation; no forces, controls, native forward call or termination on violation",
            "lifetime": "same-process explicit-device in-memory continuation only",
            "claims": "simulated measurement only; no real-world safety, calibrated impact/injury, regulatory compliance, safety controller or certified risk bound",
        },
    }


# Built-in validation exceptions must reach callers unchanged, including when
# the initial assessment fails before the caller has a scene.
_INVALID_MEASUREMENT = "_brics_invalid_safety_measurement"


def _is_invalid_measurement(error: Exception) -> bool:
    return getattr(error, _INVALID_MEASUREMENT, False) is True


class _SafetyScene(_ContactScene):
    """One new completed-boundary observation; inherited code remains sole step owner."""

    def __init__(self, config: SafetyConfig) -> None:
        if not isinstance(config, SafetyConfig):
            raise TypeError("config must be a SafetyConfig")
        self.safety_config = config
        self.failure_status: str | None = None
        super().__init__(config.contact)
        m = self.solver.mj_model
        payload = self.payload_geom_id
        if (
            tuple(m.geom_pos[payload]) != (0, 0, 0)
            or tuple(m.geom_quat[payload]) != (1, 0, 0, 0)
            or any(tuple(m.body_ipos[i]) != (0, 0, 0) for i in range(m.nbody))
        ):
            raise SimulationError("Unsupported safety payload/attachment transform")
        fixtures = []
        for name, geom in self.surface_ids.items():
            if m.geom_bodyid[geom] != 0 or tuple(m.geom_quat[geom]) != (1, 0, 0, 0):
                raise SimulationError("Unsupported safety fixture transform")
            fixtures.append(
                (
                    name,
                    BoxGeometry(
                        _vector(m.geom_pos[geom]),
                        _vector(m.geom_size[geom]),
                    ),
                )
            )
        self.measurement_geometry = PlacementGeometry(
            _vector(m.geom_size[payload]), tuple(fixtures)
        )
        self.safety_sample = self._assess(None)
        self.history = [self.safety_sample]

    def _assess(self, previous: SafetySample | None) -> SafetySample:
        try:
            return evaluate_boundary(
                self.safety_config,
                self.measurement_geometry,
                self.contact_sample,
                self.previous_native_time if previous is not None else 0,
                previous,
            )
        except (ValueError, TypeError) as error:
            setattr(error, _INVALID_MEASUREMENT, True)
            raise

    def _sample(self, step_index: int) -> ActuationSample:
        sample = super()._sample(step_index)
        if step_index:
            # Parent has copied raw force-stage contacts and validated the endpoint.
            # No forward/collision query, force write or next-input selection occurs.
            self.safety_sample = self._assess(self.safety_sample)
            # Once evaluated this boundary belongs to the transcript, even if
            # control never returns to the caller of advance().
            self.history.append(self.safety_sample)
        return sample

    def advance_safety(self, steps: int) -> list[SafetySample]:
        """Return the cached boundary and original-budget continuation, once each."""
        self._require_usable()
        _validate_steps(steps, self.config.steps - self.sample.step_index)
        result = [self.safety_sample]
        try:
            for _ in range(steps):
                self.advance(1)
                result.append(self.safety_sample)
        except Exception as error:
            self._usable = False
            self.failure_status = (
                "unsupported excursion"
                if isinstance(error, SimulationError) and error.unsupported_excursion
                else "invalid run"
                if _is_invalid_measurement(error)
                else "failed"
            )
            raise
        return result

    def _checkpoint_compatibility(self) -> str:
        return hashlib.sha256(
            json.dumps(
                {
                    "physical": super()._checkpoint_compatibility(),
                    "safety": backend_description(self.safety_config),
                    "config": asdict(self.safety_config),
                    "geometry": asdict(self.measurement_geometry),
                },
                sort_keys=True,
            ).encode()
        ).hexdigest()

    def capture_safety(self) -> "SafetyCheckpoint":
        """Copy the completed boundary and all evaluator history without processing it."""
        self._require_usable()
        _check_finite(asdict(self.safety_sample))
        checkpoint = SafetyCheckpoint(
            self.safety_config, self.capture_contact(), self.safety_sample, 1, ""
        )
        return replace(checkpoint, _digest=_safety_digest(checkpoint))

    def restore_safety(self, checkpoint: "SafetyCheckpoint") -> None:
        """Validate before writes, restore native state/cache, and never re-evaluate."""
        self._require_usable()
        _validate_safety_checkpoint(checkpoint)
        if checkpoint.config != self.safety_config:
            raise ValueError("Incompatible safety checkpoint declarations or profiles")
        self.restore_contact(checkpoint._contact)
        self.safety_sample = checkpoint.sample
        # Transcript is recording workspace, not evaluator history. The captured
        # sample independently retains all prefix-derived events/exposure/extrema.
        self.history = [checkpoint.sample]

    def native_description(self) -> dict[str, Any]:
        return {
            **super().native_description(),
            "measurement_geometry": asdict(self.measurement_geometry),
        }


def simulate_safety(config: SafetyConfig) -> list[SafetySample]:
    """Run unchanged contact physics with completed-boundary S0 measurement.

    Args:
        config: Immutable original physical/measurement configuration and total budget.

    Returns:
        New list of immutable initial/endpoint samples, including all safety history.
        Valid hazard violations complete normally and do not alter future inputs.

    Raises:
        TypeError: Invalid configuration before engine construction.
        SimulationError: Physical execution leaves its supported envelope.
        Exception: Original native/measurement errors, without replacing their cause.
    """
    scene = _SafetyScene(config)
    with _observing("replay", scene, scene.history):
        return scene.advance_safety(config.contact.wind.actuation.steps)


@dataclass(frozen=True, slots=True)
class SafetyCheckpoint:
    """Opaque copied physical/evaluator continuation, same process and explicit device.

    Attributes:
        config: Immutable original physical/hazard declarations, profiles and budget.
        sample: Completed boundary, phase, previous margins, full landing/event history,
            extrema, exposure, assessments and exactly-once absolute index.

    The wrapped PR 6 snapshot owns native integration state and inputs. Geometry and
    all metric/permission/threshold/provenance versions bind compatibility. No forward
    evaluation, persistence, portability or alternate public future is provided.
    """

    _config: SafetyConfig = field(repr=False)
    _contact: ContactCheckpoint = field(repr=False)
    _sample: SafetySample = field(repr=False)
    _revision: int = field(repr=False)
    _digest: str = field(repr=False)

    @property
    def config(self) -> SafetyConfig:
        """Original configuration; changing a threshold is incompatible continuation."""
        return self._config

    @property
    def sample(self) -> SafetySample:
        """Immutable cached observation; repeated access has no side effects."""
        return self._sample

    def __reduce__(self) -> Any:
        raise TypeError(
            "Safety checkpoints are in-memory only; persistence is unsupported"
        )


def _safety_digest(checkpoint: SafetyCheckpoint) -> str:
    return hashlib.sha256(
        repr(
            (
                checkpoint._revision,
                checkpoint.config,
                checkpoint._contact._digest,
                checkpoint.sample,
            )
        ).encode()
    ).hexdigest()


def _validate_safety_checkpoint(checkpoint: SafetyCheckpoint) -> None:
    if not isinstance(checkpoint, SafetyCheckpoint):
        raise TypeError("checkpoint must be a SafetyCheckpoint")
    if (
        not isinstance(checkpoint.config, SafetyConfig)
        or not isinstance(checkpoint._contact, ContactCheckpoint)
        or not isinstance(checkpoint.sample, SafetySample)
        or type(checkpoint._revision) is not int
        or checkpoint._revision != 1
    ):
        raise ValueError("Invalid, incomplete or incompatible safety checkpoint")
    _validate_contact_checkpoint(checkpoint._contact)
    _check_finite(asdict(checkpoint.sample))
    if (
        checkpoint._digest != _safety_digest(checkpoint)
        or checkpoint._contact.config != checkpoint.config.contact
        or checkpoint._contact.sample != checkpoint.sample.contact
        or checkpoint.sample.version != METRIC_VERSION
    ):
        raise ValueError("Invalid or inconsistent safety checkpoint boundary/history")


def capture_safety(config: SafetyConfig, step_index: int) -> SafetyCheckpoint:
    """Run to and copy an absolute completed boundary, including evaluator history.

    Args:
        config: Original immutable physical/hazard declarations and total budget.
        step_index: Boundary from zero through the original final step, inclusive.
    """
    if not isinstance(config, SafetyConfig):
        raise TypeError("config must be a SafetyConfig")
    _validate_steps(step_index, config.contact.wind.actuation.steps)
    scene = _SafetyScene(config)
    scene.advance_safety(step_index)
    return scene.capture_safety()


def continue_safety(
    checkpoint: SafetyCheckpoint, *, steps: int | None = None
) -> list[SafetySample]:
    """Restore a fresh compatible world and continue the immutable original future.

    Args:
        checkpoint: Independently owned in-memory physical/evaluator snapshot.
        steps: Additional intervals, or None for all remaining original intervals.
            Zero returns only the cached row. Count that boundary once when joining.

    Invalid/incompatible/non-finite snapshots fail before native writes. An unexpected
    native restore failure makes only the destination unusable, preserving the original
    exception. The same valid snapshot remains reusable after other worlds advance.
    """
    _validate_safety_checkpoint(checkpoint)
    remaining = (
        checkpoint.config.contact.wind.actuation.steps
        - checkpoint.sample.contact.wind.actuation.step_index
    )
    count = remaining if steps is None else steps
    _validate_steps(count, remaining)
    scene = _SafetyScene(checkpoint.config)
    scene.restore_safety(checkpoint)
    return scene.advance_safety(count)


def _probe_trajectories(
    config: SafetyConfig, snapshot_step: int, destination: str
) -> tuple[
    list[SafetySample],
    list[SafetySample],
    list[SafetySample],
    dict[str, Any],
    tuple[SafetySample, ...],
]:
    """Scene-owned verification; history interventions are private to this probe."""
    progress = _progress()
    progress.stage = "reference construction"
    source = _SafetyScene(config)
    with _observing("reference", source, source.history):
        reference = source.advance_safety(snapshot_step)
        progress.stage = "capture"
        snapshot = source.capture_safety()
        progress.checkpoint_step = source.sample.step_index
        progress.stage = "reference advance"
        servo = config.contact.wind.actuation
        remaining = servo.steps - snapshot_step
        reference.extend(source.advance_safety(remaining)[1:])
    progress.stage = "replay construction"
    replay = simulate_safety(config)
    progress.stage = "destination construction"
    target = _SafetyScene(config)
    with _observing("destination", target, target.history):
        history = None
        rows = [target.safety_sample]
        if destination == "divergent":
            progress.stage = "destination drive"
            with target._diagnostic_drive(
                snapshot.sample.contact, (row.contact for row in reference), 0.2
            ) as count:
                rows = target.advance_safety(count)
                history = {
                    "kind": "engine-driven contact/safety/command/wind history",
                    "steps": count,
                    "commands": tuple(asdict(c) for c in target.config.commands),
                    "baseline_force_x_world_n": target.wind_config.baseline_force_x_world_n,
                    "gust": None,
                    "endpoint": asdict(target.safety_sample),
                    "ever_loaded": bool(target.contact_sample.events),
                    "ever_violated": any(
                        a.violated for a in target.safety_sample.assessments
                    ),
                }
        prior = tuple(rows)
        if prior[-1] != target.safety_sample:
            raise ValueError(
                "Destination history does not end at the live safety boundary"
            )
    progress.stage = "restore"
    target.restore_safety(snapshot)
    with _observing("restored", target, target.history):
        restored = target.advance_safety(remaining)
    progress.stage = "provenance"
    provenance = {
        "representation": "placement-safety-checkpoint-v1",
        "metric_version": METRIC_VERSION,
        "compatibility_sha256": snapshot._contact._wind._servo._state.compatibility,
        "capture_step": snapshot_step,
        "remaining_steps": remaining,
        "remaining_duration_s": remaining * servo.time_step_s,
        "native_time_s": snapshot.sample.native_time_s,
        "native_dtype": "float64" if servo.device == "cpu" else "float32",
        "destination": destination,
        "divergent_history": history,
        "lifetime": "same process, explicit device, pinned runtime and immutable physical/S0 declarations",
        "boundary": "completed validated/assessed sample before next input selection; captured boundary counted once without reprocessing",
        "construction": source.native_description(),
    }
    return reference, replay, restored, provenance, prior
