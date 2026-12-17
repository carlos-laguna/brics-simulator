"""Prescribed horizontal COM loading of the bounded jointed suspension.

Wind here is a force approximation in newtons, not air velocity or calibrated
aerodynamics. The actuated scene remains the sole owner of native stepping.
"""

import hashlib
import json
from dataclasses import asdict, dataclass, field, fields, replace
from math import isfinite
from typing import Any

from brics._probe_progress import _observing, _progress
from brics._validation import _real_float
from brics.examples.actuation import (
    ActuationCheckpoint,
    ActuationConfig,
    ActuationSample,
    _ActuationScene,
)
from brics.examples.actuation import (
    _validate_checkpoint as _validate_servo_checkpoint,
)
from brics.examples.actuation import backend_description as _actuation_description
from brics.examples.free_fall import SimulationError
from brics.examples.pendulum import _validate_steps


@dataclass(frozen=True, slots=True)
class RectangularGust:
    """One immutable additive pulse, held on integer interval boundaries.

    Attributes:
        start_step: Non-negative absolute interval-start index, excluding booleans.
        duration_steps: Positive integer count. The end is exclusive and may equal
            the original episode boundary. Fractional timing is never rounded.
        increment_force_x_world_n: Signed world-X force increment in [-0.2, 0.2] N.
            Positive means +X. Zero retains the declared phase without adding force.
            There is no rise/fall ramp, random state, cursor or accumulated clock.
    """

    start_step: int
    duration_steps: int
    increment_force_x_world_n: float

    def __post_init__(self) -> None:
        for name, minimum in (("start_step", 0), ("duration_steps", 1)):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int):
                raise TypeError(f"{name} must be an integer")
            if value < minimum:
                raise ValueError(f"{name} must be at least {minimum}")
        object.__setattr__(
            self,
            "increment_force_x_world_n",
            _bounded_force(self.increment_force_x_world_n, "increment_force_x_world_n"),
        )


def _bounded_force(value: float, name: str) -> float:
    value = _real_float(value, name)
    if not isfinite(value) or not -0.2 <= value <= 0.2:
        raise ValueError(f"{name} must be finite and in [-0.2, 0.2] N")
    return value


@dataclass(frozen=True, slots=True)
class WindConfig:
    """Immutable prescribed-load episode, with a separate disturbed envelope.

    The PR 4 masses, initial preload, servo, solver and runtime guards are retained.
    Only the payload receives a world-X force at its moving COM/body origin, giving
    zero moment about COM. The force is constant over each physics interval. Its
    application point uses the interval-start pose. No drag or additional gravity
    is applied. Baseline plus gust is rejected outside +/-0.2 N, never saturated.

    Attributes:
        actuation: Original immutable physical/servo configuration and schedule.
            Non-zero wind narrows initial angle to +/-0.01 rad; zero wind retains
            PR 4's +/-0.05 rad. Exactly 1/2 ms steps, at most 6 s, taut only. All
            admitted PR 4 command schedules retain their execution guards; the
            guide lists the finite reference matrix, not an exhaustive guarantee.
        baseline_force_x_world_n: Constant signed world-X payload load, +/-0.2 N.
        gust: Optional single rectangular increment. Before onset and at/after
            removal the baseline applies. Its total end cannot exceed the original
            episode. Zero-step episodes permit a baseline but no gust.

    Validation needs no engine. Invalid types, non-finite values, unsupported loads,
    initial conditions or timing raise TypeError/ValueError before engine/output work.
    """

    actuation: ActuationConfig = field(default_factory=ActuationConfig)
    baseline_force_x_world_n: float = 0.0
    gust: RectangularGust | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.actuation, ActuationConfig):
            raise TypeError("actuation must be an ActuationConfig")
        baseline = _bounded_force(
            self.baseline_force_x_world_n, "baseline_force_x_world_n"
        )
        object.__setattr__(self, "baseline_force_x_world_n", baseline)
        increment = 0.0
        if self.gust is not None:
            if not isinstance(self.gust, RectangularGust):
                raise TypeError("gust must be one RectangularGust or None")
            if self.gust.start_step + self.gust.duration_steps > self.actuation.steps:
                raise ValueError("gust must fit within the original episode")
            increment = self.gust.increment_force_x_world_n
        _bounded_force(baseline + increment, "total wind force")
        if (baseline != 0 or increment != 0) and abs(
            self.actuation.initial_angle_rad
        ) > 0.01:
            raise ValueError("Non-zero wind requires initial angle within +/-0.01 rad")


@dataclass(frozen=True, slots=True)
class WindSample:
    """Copied servo endpoint plus preceding interval's external-load observations.

    All vectors are world (x,y,z), +Z upwards. Forces are N, moments N m about the
    payload COM, positions m. Native applied wrench is an input after transfer, not
    an independent sensor or total body force. Actual momentum references establish
    that it reaches dynamics. No native post-processing or forward call is made.

    Attributes:
        actuation: Full original servo sample; endpoint pose/velocity and its
            separate command, actuator, tendon and joint-limit clocks/labels.
        requested_wind_force_world_n: Configured baseline plus active increment.
        applied_wind_force_world_n: Validated application load; no saturation.
        newton_wind_force_world_n: Actual Newton body_f linear input, float32.
        newton_wind_torque_world_n_m: Actual Newton body_f COM moment, float32.
        native_wind_force_world_n: Native payload xfrc_applied linear input.
        native_wind_torque_world_n_m: Native payload xfrc_applied COM moment.
        application_point_world_m: Application COM from interval-start Newton pose.
        native_application_point_world_m: Native force-stage xipos, the receiving COM.
        wind_time_s: Requested/applied/Newton input time, absolute k*dt seconds.
        native_wind_time_s: Native wrench time, k*dt; distinct from endpoint time.
        application_point_time_s: Both application-point pose times, k*dt seconds.
        wind_phase: constant, before-gust, gust or after-gust at wind_time_s.

    Every wind observation is None initially, including configured input: no interval
    was applied. Reading a sample never selects the next input or advances physics.
    """

    actuation: ActuationSample
    requested_wind_force_world_n: tuple[float, float, float] | None = None
    applied_wind_force_world_n: tuple[float, float, float] | None = None
    newton_wind_force_world_n: tuple[float, float, float] | None = None
    newton_wind_torque_world_n_m: tuple[float, float, float] | None = None
    native_wind_force_world_n: tuple[float, float, float] | None = None
    native_wind_torque_world_n_m: tuple[float, float, float] | None = None
    application_point_world_m: tuple[float, float, float] | None = None
    native_application_point_world_m: tuple[float, float, float] | None = None
    wind_time_s: float | None = None
    native_wind_time_s: float | None = None
    application_point_time_s: float | None = None
    wind_phase: str | None = None


@dataclass(frozen=True, slots=True)
class WindCheckpoint:
    """Opaque copied checkpoint for same-process/device disturbed continuation.

    Native integration inputs/warm starts, Newton reduced inputs and servo memory
    are captured by the original scene. This wrapper binds the immutable force
    profile and cached wind observation. Current/following body forces are cleared
    or overwritten before next use, and the stateless gust derives from the absolute
    interval index. No native handles or persistent representation are exposed.

    Attributes:
        config: Original physical, command and wind profiles and episode budget.
        sample: Cached boundary observation, including the already completed force
            interval. Reading it does not apply the next wind or evaluate forward.
    """

    _config: WindConfig = field(repr=False)
    _servo: ActuationCheckpoint = field(repr=False)
    _sample: WindSample = field(repr=False)
    _revision: int = field(repr=False)
    _digest: str = field(repr=False)

    @property
    def config(self) -> WindConfig:
        """Return the unchanged original configuration and remaining-budget basis."""
        return self._config

    @property
    def sample(self) -> WindSample:
        """Return the immutable cached boundary without native evaluation."""
        return self._sample

    def __reduce__(self) -> Any:
        raise TypeError(
            "Wind checkpoints are in-memory only; persistence is unsupported"
        )


def _wind_digest(checkpoint: WindCheckpoint) -> str:
    return hashlib.sha256(
        repr(
            (
                checkpoint._revision,
                checkpoint.config,
                checkpoint._servo._digest,
                checkpoint.sample,
            )
        ).encode()
    ).hexdigest()


def _validate_wind_sample(sample: WindSample) -> None:
    for item in fields(WindSample):
        if item.name in ("actuation", "wind_phase"):
            continue
        value = getattr(sample, item.name)
        values = value if isinstance(value, tuple) else (value,)
        if any(v is not None and not isfinite(v) for v in values):
            raise ValueError(f"Non-finite wind checkpoint observation: {item.name}")


def _validate_wind_checkpoint(checkpoint: WindCheckpoint) -> None:
    if not isinstance(checkpoint, WindCheckpoint):
        raise TypeError("checkpoint must be a WindCheckpoint")
    if (
        checkpoint._revision != 1
        or not isinstance(checkpoint.config, WindConfig)
        or not isinstance(checkpoint.sample, WindSample)
        or not isinstance(checkpoint._servo, ActuationCheckpoint)
        or checkpoint._digest != _wind_digest(checkpoint)
    ):
        raise ValueError("Invalid, incomplete or incompatible wind checkpoint")
    state = _validate_servo_checkpoint(checkpoint._servo)
    if (
        state.config != checkpoint.config.actuation
        or state.sample != checkpoint.sample.actuation
    ):
        raise ValueError("Inconsistent wind checkpoint boundary or configuration")
    _validate_wind_sample(checkpoint.sample)


def capture_wind(config: WindConfig, step_index: int) -> WindCheckpoint:
    """Run to an absolute completed boundary and copy the disturbed checkpoint.

    Args:
        config: Original immutable wind/servo configuration, same-device lifetime.
        step_index: Integer boundary from zero through the original final step.
            Capture follows transfer/FK, swap and validated sampling; no warm-up,
            next-input selection, forward evaluation or extra integration occurs.

    Raises:
        TypeError: For malformed configuration/index before engine work.
        ValueError: For an index outside the original budget.
        SimulationError: For unavailable runtime/device or invalid native state.
    """
    if not isinstance(config, WindConfig):
        raise TypeError("config must be a WindConfig")
    _validate_steps(step_index, config.actuation.steps)
    scene = _WindScene(config)
    scene.advance_wind(step_index)
    return scene.capture_wind()


def continue_wind(
    checkpoint: WindCheckpoint, *, steps: int | None = None
) -> list[WindSample]:
    """Restore a fresh compatible scene and continue its unchanged original future.

    Args:
        checkpoint: Copied snapshot from this process, explicit device and pinned
            runtime. Configuration, application point and original schedules must
            match; no alternate future or portable/persistent state is supported.
        steps: Additional step count; None uses the original remaining budget.
            Zero returns just the cached boundary, including at the episode end.

    Returns:
        A new list of immutable observations beginning with the captured boundary.
        When joining a prefix, count that boundary once; its force interval is past.

    Raises:
        TypeError: For malformed checkpoint or count.
        ValueError: For invalid/incompatible state or exceeded original budget,
            before native writes where detectable. An unexpected native failure
            preserves its exception and renders only that destination unusable.
        SimulationError: For unsupported runtime/device or failed continuation.
    """
    _validate_wind_checkpoint(checkpoint)
    remaining = (
        checkpoint.config.actuation.steps - checkpoint.sample.actuation.step_index
    )
    count = remaining if steps is None else steps
    _validate_steps(count, remaining)
    scene = _WindScene(checkpoint.config)
    scene.restore_wind(checkpoint)
    return scene.advance_wind(count)


def backend_description(config: WindConfig) -> dict[str, Any]:
    """Return fresh scene-owned model, force-path and timing facts for config."""
    if not isinstance(config, WindConfig):
        raise TypeError("config must be a WindConfig")
    return {
        **_actuation_description(config.actuation),
        "wind": True,
        "wind_model": "prescribed load in N; no aerodynamic calibration or wind velocity",
        "wind_body": "payload only",
        "wind_frame": "world; signed X; zero Y/Z",
        "wind_application_point_body_m": [0.0, 0.0, 0.0],
        "wind_application_point": "payload COM and body origin; follows interval-start pose",
        "wind_moment_about_com_world_n_m": [0.0, 0.0, 0.0],
        "wind_path": "clear current body_f; apply once; Newton transfers to native xfrc_applied; joint_f remains zero",
        "wind_wrench_order": "world Fx,Fy,Fz N then world COM torque Tx,Ty,Tz N m",
        "wind_observation": "native applied wrench input, not a measured aerodynamic or total force",
        "wind_bounds_n": {
            "baseline": [-0.2, 0.2],
            "gust_increment": [-0.2, 0.2],
            "total": [-0.2, 0.2],
        },
        "wind_bounds_policy": "reject unsupported configuration; no saturation",
        "wind_profile": {
            "baseline_force_x_world_n": config.baseline_force_x_world_n,
            "gust": asdict(config.gust) if config.gust else None,
        },
        "wind_timing": "absolute integer k; baseline+increment on [start,end); baseline otherwise; constant over interval; no ramp",
        "wind_update_order": "select servo then wind; clear; apply; transfer/step once; FK/swap; sample; capture",
        "wind_state": "stateless profile; no cursor, random generator, delay or accumulated clock",
        "supported_envelope": "PR 4 masses/servo/taut guards; 1/2 ms; <=6 s; non-zero wind initial angle +/-0.01 rad; baseline/increment/total +/-0.2 N",
    }


def simulate_wind(config: WindConfig) -> list[WindSample]:
    """Run one prescribed-load episode with copied initial and endpoint samples.

    Args:
        config: Validated wind and original servo configuration.

    Raises:
        TypeError: For a wrong config before engine work.
        SimulationError: For unavailable engine/device, non-finite observations or
            departure from the taut/travel/force contract. No partial result is
            returned. Unexpected backend exceptions retain their identity.
    """
    scene = _WindScene(config)
    with _observing("replay", scene):
        return scene.advance_wind(config.actuation.steps)


class _WindScene(_ActuationScene):
    """Narrow extension of the servo lifecycle; no second step authority."""

    def __init__(self, config: WindConfig) -> None:
        if not isinstance(config, WindConfig):
            raise TypeError("config must be a WindConfig")
        self.wind_config = config
        super().__init__(config.actuation)
        mapping = self.solver.mjc_body_to_newton.numpy()[0]
        matches = [i for i, body in enumerate(mapping) if body == self.payload]
        if len(matches) != 1:
            raise SimulationError("Unsupported native wind body mapping")
        self.native_payload_id = matches[0]

    def _select_command(self, step_index: int) -> None:
        super()._select_command(step_index)
        config = self.wind_config
        force = config.baseline_force_x_world_n
        phase = "constant"
        if config.gust is not None:
            gust = config.gust
            phase = (
                "before-gust"
                if step_index < gust.start_step
                else "gust"
                if step_index < gust.start_step + gust.duration_steps
                else "after-gust"
            )
            if phase == "gust":
                force += gust.increment_force_x_world_n
        self._wind_request = (force, 0.0, 0.0)
        self._wind_phase = phase
        self._wind_point = self.sample.position_world_m

    def _apply_body_forces(self) -> None:
        # Called only after current.clear_forces, before the one authoritative step.
        forces = self.current.body_f.numpy()
        forces[self.payload] = (*self._wind_request, 0.0, 0.0, 0.0)
        self.current.body_f.assign(forces)
        self._newton_wrench = tuple(
            map(float, self.current.body_f.numpy()[self.payload])
        )

    def _sample(self, step_index: int) -> ActuationSample:
        sample = super()._sample(step_index)
        if not step_index:
            self.wind_sample = WindSample(sample)
            return sample
        if self.config.device == "cpu":
            data = self.solver.mj_data
            wrench = data.xfrc_applied[self.native_payload_id]
            point = data.xipos[self.native_payload_id]
        else:
            data = self.solver.mjw_data
            wrench = data.xfrc_applied.numpy()[0, self.native_payload_id]
            point = data.xipos.numpy()[0, self.native_payload_id]
        native = tuple(map(float, wrench))
        position = tuple(map(float, point))
        if not all(map(isfinite, (*native, *position, *self._newton_wrench))):
            raise SimulationError(
                f"Non-finite wind observation at interval {step_index - 1}"
            )
        expected = (*self._wind_request, 0.0, 0.0, 0.0)
        if native != self._newton_wrench or any(
            abs(actual - requested) > 2e-8
            for actual, requested in zip(native, expected, strict=True)
        ):
            raise SimulationError(
                f"Invalid wind transfer at interval {step_index - 1}: native_wrench={native}, Newton_wrench={self._newton_wrench}"
            )
        time = (step_index - 1) * self.config.time_step_s
        self.wind_sample = WindSample(
            sample,
            self._wind_request,
            self._wind_request,
            (self._newton_wrench[0], self._newton_wrench[1], self._newton_wrench[2]),
            (self._newton_wrench[3], self._newton_wrench[4], self._newton_wrench[5]),
            (native[0], native[1], native[2]),
            (native[3], native[4], native[5]),
            self._wind_point,
            (position[0], position[1], position[2]),
            time,
            time,
            time,
            self._wind_phase,
        )
        return sample

    def advance_wind(self, steps: int) -> list[WindSample]:
        """Observe each completed step of the original lifecycle and budget."""
        self._require_usable()
        _validate_steps(steps, self.config.steps - self.sample.step_index)
        result = [self.wind_sample]
        for _ in range(steps):
            self.advance(1)
            result.append(self.wind_sample)
        return result

    def _checkpoint_compatibility(self) -> str:
        # Bind force profile/point semantics in addition to the original native model.
        return hashlib.sha256(
            json.dumps(
                {
                    "servo": super()._checkpoint_compatibility(),
                    "wind": backend_description(self.wind_config),
                },
                sort_keys=True,
            ).encode()
        ).hexdigest()

    def capture_wind(self) -> WindCheckpoint:
        """Copy native state and cached wind without consuming the next interval."""
        try:
            _validate_wind_sample(self.wind_sample)
        except ValueError as error:
            raise SimulationError(str(error)) from error
        checkpoint = WindCheckpoint(
            self.wind_config, self.capture(), self.wind_sample, 1, ""
        )
        return replace(checkpoint, _digest=_wind_digest(checkpoint))

    def restore_wind(self, checkpoint: WindCheckpoint) -> None:
        """Reject incompatibility before writes, then restore without evaluation."""
        self._require_usable()
        _validate_wind_checkpoint(checkpoint)
        if checkpoint.config != self.wind_config:
            raise ValueError("Incompatible wind checkpoint configuration")
        self.restore(checkpoint._servo)
        self.wind_sample = checkpoint.sample
        # _wind_request/phase/point/Newton wrench are ordinary-step workspace.
        # They are overwritten before use; the cached completed sample is retained.


def _probe_trajectories(
    config: WindConfig, snapshot_step: int, destination: str
) -> tuple[list[WindSample], list[WindSample], list[WindSample], dict[str, Any]]:
    """Scene-owned replay/restore with a private actual-force divergent history."""
    from brics.examples.actuation import VelocityCommand
    from brics.examples.pendulum import _ENGINE_VERSIONS

    progress = _progress()
    progress.stage = "reference construction"
    source = _WindScene(config)
    with _observing("reference", source):
        reference = source.advance_wind(snapshot_step)
        progress.stage = "capture"
        snapshot = source.capture_wind()
        progress.checkpoint_step = source.sample.step_index
        progress.stage = "reference advance"
        remaining = config.actuation.steps - snapshot_step
        reference.extend(source.advance_wind(remaining)[1:])
    progress.stage = "replay construction"
    replay = simulate_wind(config)
    progress.stage = "destination construction"
    target = _WindScene(config)
    with _observing("destination", target):
        history: dict[str, Any] | None = None
        if destination == "divergent":
            progress.stage = "destination drive"
            count = min(100, config.actuation.steps)
            native = snapshot.sample.native_wind_force_world_n
            force = -0.2 if native and native[0] > 0 else 0.2
            # Entirely zero-wind episodes retain PR 4's wider initial-angle range.
            # Their private history must also remain a valid zero-wind configuration.
            if abs(config.actuation.initial_angle_rad) > 0.01:
                force = 0.0
            first = (
                config.actuation.commands[0].velocity_z_world_m_s
                if config.actuation.commands
                and config.actuation.commands[0].step_index == 0
                else 0
            )
            speed = -0.05 if first > 0 else 0.05
            commands: tuple[VelocityCommand, ...] = (VelocityCommand(0, speed),)
            if count > 50:
                commands += (VelocityCommand(50, -speed),)
            # Private verification history only. Restore still requires exact original
            # immutable configuration and compiled model, with no alternate-future API.
            target.wind_config = replace(
                config, baseline_force_x_world_n=force, gust=None
            )
            target.config = replace(config.actuation, commands=commands)
            target.advance_wind(count)
            history = {
                "kind": "command-only" if force == 0 else "force-and-command",
                "steps": count,
                "baseline_force_x_world_n": force,
                "gust": None,
                "commands": [asdict(c) for c in commands],
                "endpoint": asdict(target.wind_sample),
            }
            target.wind_config, target.config = config, config.actuation
    progress.stage = "restore"
    target.restore_wind(snapshot)
    with _observing("restored", target):
        restored = target.advance_wind(remaining)
    progress.stage = "provenance"
    provenance = {
        "representation": "wind-native-integration-v1",
        "compatibility_sha256": snapshot._servo._state.compatibility,
        "versions": dict(_ENGINE_VERSIONS),
        "native_dtype": "float64" if config.actuation.device == "cpu" else "float32",
        "native_time_s": snapshot._servo._state.previous_native_time,
        "solver_step": snapshot._servo._state.solver_step,
        "capture_step": snapshot.sample.actuation.step_index,
        "remaining_steps": remaining,
        "remaining_duration_s": remaining * config.actuation.time_step_s,
        "captured_wind_phase": snapshot.sample.wind_phase,
        "gust": asdict(config.gust) if config.gust else None,
        "lifetime": "originating process; same device, pinned runtime, immutable model and original force/command profiles",
        "capture_boundary": "completed transfer/FK, swap and validated sample; next interval not selected",
        "boundary_sample": "included once; wind and servo observations retain preceding interval clocks",
        "destination": destination,
        "divergent_history": history,
        "force_state": "native INTEGRATION includes non-zero xfrc; Newton body_f and native inputs overwritten at next ordinary step; cached observation captured separately",
        "schedule_policy": "original force and command profiles and total budget immutable; stateless gust from absolute index",
    }
    return reference, replay, restored, provenance
