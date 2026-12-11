"""Prescribed horizontal COM loading of the bounded jointed suspension.

Wind here is a force approximation in newtons, not air velocity or calibrated
aerodynamics. The actuated scene remains the sole owner of native stepping.
"""

from dataclasses import asdict, dataclass, field
from math import isfinite
from typing import Any

from brics._validation import _real_float
from brics.examples.actuation import ActuationConfig, ActuationSample, _ActuationScene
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
