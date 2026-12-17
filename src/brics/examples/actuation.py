"""Bounded jointed support with one native velocity servo and a unilateral tendon.

The procedural masses, geometry and servo law are declared in the actuation guide.
Configuration and samples need no optional engine. Native objects stay scene-owned.
"""

import hashlib
import json
import os
import re
from dataclasses import asdict, dataclass, field, replace
from importlib.metadata import version
from math import atan2, cos, hypot, isfinite, sin, sqrt
from typing import Any

from brics._probe_progress import _observing, _progress
from brics._validation import _real_float
from brics.examples.free_fall import SimulationError
from brics.examples.pendulum import _ENGINE_VERSIONS, _validate_steps


@dataclass(frozen=True, slots=True)
class VelocityCommand:
    """A held world-Z support velocity request at an absolute physics boundary.

    Attributes:
        step_index: Non-negative integer interval-start index, excluding booleans.
            The command is first applied during the step starting at this index.
        velocity_z_world_m_s: Finite requested velocity in m/s, positive upwards.
            Requests outside +/-0.05 m/s are valid and saturate before transfer;
            they are neither observed motion nor a physical speed guarantee.
    """

    step_index: int
    velocity_z_world_m_s: float

    def __post_init__(self) -> None:
        if isinstance(self.step_index, bool) or not isinstance(self.step_index, int):
            raise TypeError("step_index must be an integer")
        if self.step_index < 0:
            raise ValueError("step_index must be non-negative")
        value = _real_float(self.velocity_z_world_m_s, "velocity_z_world_m_s")
        if not isfinite(value):
            raise ValueError("velocity_z_world_m_s must be finite")
        object.__setattr__(self, "velocity_z_world_m_s", value)


@dataclass(frozen=True, slots=True)
class ActuationConfig:
    """Immutable episode inputs for the bounded, contact-free servo reference.

    World +Z is up. A 1 kg support slides along world Z through the origin, with
    native soft travel limits +/-0.1 m. A 1 kg free payload hangs from its COM on
    the nominal 1 m upper-limit tendon. Both inertias are diagonal .004 kg m².
    Gravity is -9.81 m/s². Initial support position/velocity are zero; payload
    radius is 1.0004 m, with identity orientation and zero initial velocities.
    No warm-up is performed. The native servo is F=19.62+100*(u-v) N, clipped
    at the configured effort. It has no position feedback, activation or delay.
    The guide distinguishes these declared model choices from calibration.

    Attributes:
        commands: Copied tuple of VelocityCommand events in strictly increasing
            order, each before steps. Empty means hold zero throughout. Before
            the first event the request is zero; the final request remains held.
            There is no interpolation, target integration or slew limiter.
        initial_angle_rad: Release angle from downward vertical towards +X,
            within +/-0.05 rad. Non-zero swing has its own motion references.
        effort_limit_n: Native symmetric actuator-force limit, 22 through 25 N.
            Saturation can prevent tracking; this is not a total reaction limit.
        time_step_s: Exactly 0.001 or 0.002 s; no timing is silently rounded.
        steps: Non-negative integer count, excluding booleans, at most 6 s total.
        device: Explicit cpu or cuda:N; unavailable devices fail without fallback.

    Raises:
        TypeError: For malformed commands, steps or non-real physical scalars.
        ValueError: For non-finite or unsupported inputs, duplicate/out-of-order
            events or events with no interval left in the original episode.
    """

    commands: tuple[VelocityCommand, ...] = ()
    initial_angle_rad: float = 0.0
    effort_limit_n: float = 25.0
    time_step_s: float = 0.002
    steps: int = 2500
    device: str = "cuda:0"

    def __post_init__(self) -> None:
        for name, lower, upper in (
            ("initial_angle_rad", -0.05, 0.05),
            ("effort_limit_n", 22.0, 25.0),
        ):
            value = _real_float(getattr(self, name), name)
            object.__setattr__(self, name, value)
            if not isfinite(value) or not lower <= value <= upper:
                raise ValueError(f"{name} must be finite and in [{lower}, {upper}]")
        dt = _real_float(self.time_step_s, "time_step_s")
        object.__setattr__(self, "time_step_s", dt)
        if dt not in (0.001, 0.002):
            raise ValueError("time_step_s must be exactly 0.001 or 0.002 s")
        if isinstance(self.steps, bool) or not isinstance(self.steps, int):
            raise TypeError("steps must be an integer")
        if not 0 <= self.steps <= 6.0 / dt:
            raise ValueError("steps must be non-negative with duration at most 6 s")
        if not isinstance(self.device, str) or not re.fullmatch(
            r"cpu|cuda:[0-9]+", self.device
        ):
            raise ValueError("device must be 'cpu' or explicit 'cuda:N'")
        commands = tuple(self.commands)
        previous = -1
        for command in commands:
            if not isinstance(command, VelocityCommand):
                raise TypeError("commands must contain VelocityCommand values")
            if not previous < command.step_index < self.steps:
                raise ValueError("schedule steps must increase and precede episode end")
            previous = command.step_index
        object.__setattr__(self, "commands", commands)


@dataclass(frozen=True, slots=True)
class ActuationSample:
    """Copied endpoint state and preceding input/force observations in SI units.

    All vectors use right-handed world coordinates, +Z up. Payload position and
    linear velocity refer to its COM. Quaternion order is scalar-first w,x,y,z,
    body-local to world. Anchor site, COM and slide origin coincide. Joint q is
    world-Z displacement in metres; qd is world-Z velocity in m/s.

    Attributes:
        step_index: Absolute completed physics-step count.
        time_s: Endpoint time, step_index * time_step_s, seconds.
        position_world_m: Payload COM position (x,y,z), metres.
        rotation_world_wxyz: Payload body-to-world quaternion, dimensionless.
        velocity_world_m_s: Payload COM linear velocity (x,y,z), m/s.
        angular_velocity_world_rad_s: Payload angular velocity (x,y,z), rad/s.
        anchor_position_world_m: Realised support COM/site position, metres.
        anchor_velocity_world_m_s: Realised support COM/site velocity, m/s.
        joint_position_m: Realised slide coordinate, positive upwards, metres.
        joint_velocity_m_s: Realised slide coordinate rate, m/s.
        line_length_m: Endpoint site separation, including numerical compliance.
        geometry_state: Endpoint slack/boundary/extended using the 1 um band.
        tension_n: Native named-tendon limit force, tensile-positive, newtons.
        tension_time_s: Force input-stage time; unavailable initially.
        loading_state: Positive tension is loaded, zero is unloaded; no threshold.
        requested_velocity_z_world_m_s: Held request for the preceding interval.
        applied_velocity_z_world_m_s: Request saturated to +/-0.05 m/s.
        native_input_m_s: Actual native ctrl after Newton's float32 transfer.
        command_time_s: Boundary at which the preceding input was applied, seconds.
        request_step_index: Absolute selection boundary of the held request;
            zero for the implicit initial zero command.
        schedule_index: Event index, -1 for implicit initial hold.
        actuator_effort_n: Native actuator_force, signed positive upwards, newtons.
        generalised_actuation_n: Native qfrc_actuator at the slide DOF, newtons;
            equal to actuator effort for this unit transmission only.
        actuator_time_s: Actuator and joint-limit evaluation time, seconds.
        joint_limit_force_n: Signed native slide-limit reaction, separately from
            actuator effort and tendon reaction, newtons.
        joint_limit_state: Active lower/upper/none row at actuator_time_s.
        speed_limited: Whether the requested input was saturated by the application.
        effort_saturated: Whether native actuator force reached its effort bound.

    Input, force and their labels/times are None initially: no interval was run.
    Later force/input times equal (step_index-1)*dt, never endpoint time. Reading
    samples neither evaluates dynamics nor selects a command. Raw force is not
    smoothed or clipped by observation. Native accumulated time is checkpointed
    separately from the public step clock.
    """

    step_index: int
    time_s: float
    position_world_m: tuple[float, float, float]
    rotation_world_wxyz: tuple[float, float, float, float]
    velocity_world_m_s: tuple[float, float, float]
    angular_velocity_world_rad_s: tuple[float, float, float]
    anchor_position_world_m: tuple[float, float, float]
    anchor_velocity_world_m_s: tuple[float, float, float]
    joint_position_m: float
    joint_velocity_m_s: float
    line_length_m: float
    geometry_state: str
    tension_n: float | None = None
    tension_time_s: float | None = None
    loading_state: str | None = None
    requested_velocity_z_world_m_s: float | None = None
    applied_velocity_z_world_m_s: float | None = None
    native_input_m_s: float | None = None
    command_time_s: float | None = None
    request_step_index: int | None = None
    schedule_index: int | None = None
    actuator_effort_n: float | None = None
    generalised_actuation_n: float | None = None
    actuator_time_s: float | None = None
    joint_limit_force_n: float | None = None
    joint_limit_state: str | None = None
    speed_limited: bool | None = None
    effort_saturated: bool | None = None


_CHECKPOINT_PROCESS = object()


@dataclass(frozen=True, slots=True)
class _CheckpointState:
    revision: int
    config: ActuationConfig
    compatibility: str
    native: tuple[float, ...]
    joint_q: tuple[float, ...]
    joint_qd: tuple[float, ...]
    controls: tuple[tuple[float, ...], ...]
    solver_step: int
    previous_native_time: float
    sample: ActuationSample
    schedule_index: int
    request_step_index: int
    requested_velocity: float
    applied_velocity: float


@dataclass(frozen=True, slots=True)
class ActuationCheckpoint:
    """Opaque, immutable in-memory snapshot produced by ``capture_actuation``.

    Owns copied host values; advancing or destroying a source/destination cannot
    change it. Valid only in its originating process, on the same explicit device,
    pinned engine versions, procedural model/settings and original configuration.
    Native handles are not exposed. Persistence and concurrent stepping are not
    supported. Private fields and direct construction are not an interchange API.

    Attributes:
        sample: Captured endpoint and cached preceding-stage native tension.
            Step zero retains unavailable force. Reading never evaluates physics.
        config: Original configuration, including schedule and total step budget.
    """

    _state: _CheckpointState = field(repr=False)
    _digest: str = field(repr=False)
    _process: object = field(repr=False)
    _pid: int = field(repr=False)

    @property
    def sample(self) -> ActuationSample:
        """Return the immutable captured observation without native evaluation."""
        return self._state.sample

    @property
    def config(self) -> ActuationConfig:
        """Return the original episode configuration and unchanged budget."""
        return self._state.config

    def __reduce__(self) -> Any:
        raise TypeError(
            "Actuation checkpoints are in-memory only; persistence is unsupported"
        )


def _checkpoint_digest(state: _CheckpointState) -> str:
    return hashlib.sha256(repr(state).encode()).hexdigest()


def _validate_checkpoint(checkpoint: ActuationCheckpoint) -> _CheckpointState:
    if not isinstance(checkpoint, ActuationCheckpoint):
        raise TypeError("checkpoint must be an ActuationCheckpoint")
    state = checkpoint._state
    if (
        not isinstance(state, _CheckpointState)
        or state.revision != 1
        or checkpoint._process is not _CHECKPOINT_PROCESS
        or checkpoint._pid != os.getpid()
        or checkpoint._digest != _checkpoint_digest(state)
    ):
        raise ValueError("Invalid, incomplete or incompatible checkpoint")
    return state


def capture_actuation(config: ActuationConfig, step_index: int) -> ActuationCheckpoint:
    """Run a fresh episode to an absolute boundary and capture its continuation.

    Args:
        config: Original bounded scene configuration; no duration is restarted.
        step_index: Integer completed-step index from zero through config.steps.
            Capture follows integration, state transfer, buffer swap and validated
            sampling. It performs no additional force evaluation or warm-up.

    Returns:
        An independent in-memory snapshot, usable after the source is destroyed.

    Raises:
        TypeError: For incorrect configuration or step-index types.
        ValueError: For a step outside the original episode.
        SimulationError: For unsupported runtime or invalid physical state.
    """
    if not isinstance(config, ActuationConfig):
        raise TypeError("config must be an ActuationConfig")
    _validate_steps(step_index, config.steps)
    scene = _ActuationScene(config)
    scene.advance(step_index)
    return scene.capture()


def continue_actuation(
    checkpoint: ActuationCheckpoint,
    *,
    steps: int | None = None,
) -> list[ActuationSample]:
    """Restore into a fresh compatible destination and return absolute samples.

    Args:
        checkpoint: Snapshot returned by this scene in the current process.
        steps: Number of additional steps, or None for the remaining original
            budget. Zero returns just the checkpoint observation.

    Returns:
        A caller-owned list beginning with the captured sample. To join to a
        prefix, omit either its final sample or this first sample. Time and step
        indices never restart, and command schedule never changes.

    Raises:
        TypeError: For incorrect checkpoint or steps types.
        ValueError: For an invalid/incompatible checkpoint or exceeded budget,
            before constructing the destination when detectable without an engine.
        SimulationError: For dependency/device, restore or continuation failure.
    """
    state = _validate_checkpoint(checkpoint)
    remaining = state.config.steps - state.sample.step_index
    count = remaining if steps is None else steps
    _validate_steps(count, remaining)
    scene = _ActuationScene(state.config)
    scene.restore(checkpoint)
    return scene.advance(count)


# Fixed model choices, not calibrated hardware parameters or public tuning modes.
_SUPPORT_MASS_KG = 1.0
_PAYLOAD_MASS_KG = 1.0
_GAIN_N_S_M = 100.0
_SOLREF = (0.02, 1.0)
_SOLIMP = (0.9, 0.95, 0.001, 0.5, 2.0)
_SPEED_LIMIT_M_S = 0.05
_TRAVEL_M = 0.1
_MAX_POLAR_ANGLE_RAD = 0.1


def backend_description(config: ActuationConfig) -> dict[str, Any]:
    """Return fresh scene-owned construction and timing facts for the given config."""
    if not isinstance(config, ActuationConfig):
        raise TypeError("config must be an ActuationConfig")
    return {
        "engine": "newton",
        "solver": "SolverMuJoCo",
        "execution": "MuJoCo C" if config.device == "cpu" else "MuJoCo Warp",
        "integrator": "euler",
        "constraint_solver": "newton",
        "iterations": 100,
        "tolerance": 1e-8,
        "update_data_interval": 1,
        "support_mass_kg": _SUPPORT_MASS_KG,
        "payload_mass_kg": _PAYLOAD_MASS_KG,
        "support_inertia_diagonal_kg_m2": [0.004] * 3,
        "payload_inertia_diagonal_kg_m2": [0.004] * 3,
        "gravity_z_world_m_s2": -9.81,
        "world_up_axis": "+Z",
        "joint": "world-Z slide; q=anchor world Z; qd=anchor world-Z velocity",
        "joint_origin_world_m": [0.0, 0.0, 0.0],
        "joint_axis_world": [0.0, 0.0, 1.0],
        "joint_travel_m": [-_TRAVEL_M, _TRAVEL_M],
        "travel_policy": "native soft limits; reject excursion beyond +/-0.102 m",
        "joint_damping_n_s_m": 0.0,
        "joint_armature_kg": 0.0,
        "actuator": "native general affine velocity servo; CTRL_DIRECT",
        "transmission": "joint; unit gear, actuator force equals generalised actuation",
        "servo_law": "F=clip(feed_forward + gain*(native_ctrl - qd), +/-effort_limit)",
        "velocity_gain_n_s_m": _GAIN_N_S_M,
        "feed_forward_n": 9.81 * (_SUPPORT_MASS_KG + _PAYLOAD_MASS_KG),
        "body_gravity_compensation": False,
        "effort_limit_n": config.effort_limit_n,
        "request_policy": "saturate finite requests to +/-0.05 m/s; native ctrl also limited",
        "speed_limit_m_s": _SPEED_LIMIT_M_S,
        "command_timing": "select at interval-start integer step; hold to next event and after final event",
        "initial_command_m_s": 0.0,
        "warm_up": False,
        "controller_state": "held request and schedule cursor only; no integral, activation, delay or rate limiter",
        "tendon_name": "line",
        "tendon_range_m": [0.0, 1.0],
        "attachment": "straight two-site spatial tendon; support and payload COM",
        "initial_extension_m": 0.0004,
        "tendon_stiffness_n_m": 0.0,
        "tendon_damping_n_s_m": 0.0,
        "tendon_margin_m": 0.0,
        "tendon_frictionloss_n": 0.0,
        "solreflimit": list(_SOLREF),
        "solimplimit": list(_SOLIMP),
        "joint_solreflimit": list(_SOLREF),
        "joint_solimplimit": list(_SOLIMP),
        "force_source": "native named tendon-limit and slide-limit rows; actuator_force and qfrc_actuator separately",
        "force_timing": "preceding interval input stage; unavailable initially",
        "geometry_tolerance_m": 1e-6,
        "loading_policy": "strict positive native tension; zero unloading or slack fails this taut envelope",
        "ground_contact": False,
        "wind": False,
        "drag": False,
        "supported_envelope": "1 kg support and payload; 1 m line; +/-0.05 rad initial angle; 1/2 ms; <=6 s; taut only",
    }


def simulate_actuation(config: ActuationConfig) -> list[ActuationSample]:
    """Run one fresh servo episode, returning copied initial and endpoint samples.

    Args:
        config: Validated scene configuration and immutable command schedule.

    Raises:
        TypeError: For an incorrect configuration, before engine construction.
        SimulationError: For missing dependencies/device, non-finite results or
            unsupported slack, unloading or excursions. No partial trajectory is
            returned. Unexpected backend exceptions retain their traceback.
    """
    scene = _ActuationScene(config)
    with _observing("replay", scene):
        return scene.advance(config.steps)


class _ActuationScene:
    """Sole owner of construction, command selection, native inputs and stepping."""

    def __init__(self, config: ActuationConfig) -> None:
        if not isinstance(config, ActuationConfig):
            raise TypeError("config must be an ActuationConfig")
        try:
            import mujoco
            import mujoco_warp  # noqa: F401 -- require the complete pinned runtime
            import newton
            import warp as wp
        except ModuleNotFoundError as error:
            if error.name not in {"newton", "warp", "mujoco", "mujoco_warp"}:
                raise
            raise SimulationError(
                "Actuation requires 'brics[newton]'; install the pinned optional engine."
            ) from error
        available = {str(item) for item in wp.get_devices()}
        if config.device not in available:
            raise SimulationError(
                f"Requested device {config.device!r} is unavailable. Available devices: {sorted(available)}. No automatic fallback."
            )
        builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0.0, 0.0, -9.81))
        x, z = (
            1.0004 * sin(config.initial_angle_rad),
            -1.0004 * cos(config.initial_angle_rad),
        )
        solref = " ".join(map(str, _SOLREF))
        solimp = " ".join(map(str, _SOLIMP))
        feed_forward = 9.81 * (_SUPPORT_MASS_KG + _PAYLOAD_MASS_KG)
        builder.add_mjcf(
            self._model_xml(f'''
        <mujoco model="brics_actuation"><option gravity="0 0 -9.81"/>
          <worldbody>
            <body name="anchor">
              <joint name="anchor_slide" type="slide" axis="0 0 1" limited="true"
                range="{-_TRAVEL_M} {_TRAVEL_M}" damping="0" armature="0"
                solreflimit="{solref}" solimplimit="{solimp}"/>
              <inertial pos="0 0 0" mass="{_SUPPORT_MASS_KG}" diaginertia=".004 .004 .004"/>
              <site name="anchor_site"/>
            </body>
            <body name="payload" pos="{x} 0 {z}">
              <freejoint name="payload_free"/>
              <inertial pos="0 0 0" mass="{_PAYLOAD_MASS_KG}" diaginertia=".004 .004 .004"/>
              <site name="payload_site"/>
            </body>
          </worldbody>
          <tendon><spatial name="line" limited="true" range="0 1" stiffness="0"
            damping="0" frictionloss="0" margin="0" solreflimit="{solref}"
            solimplimit="{solimp}"><site site="anchor_site"/>
            <site site="payload_site"/></spatial></tendon>
          <actuator><general name="support_servo" joint="anchor_slide" gear="1"
            dyntype="none" gaintype="fixed" biastype="affine" gainprm="{_GAIN_N_S_M}"
            biasprm="{feed_forward} 0 {-_GAIN_N_S_M}" ctrllimited="true"
            ctrlrange="{-_SPEED_LIMIT_M_S} {_SPEED_LIMIT_M_S}" forcelimited="true"
            forcerange="{-config.effort_limit_n} {config.effort_limit_n}"/></actuator>
        </mujoco>''')
        )
        model = builder.finalize(device=config.device)
        solver = newton.solvers.SolverMuJoCo(
            model,
            use_mujoco_cpu=config.device == "cpu",
            integrator="euler",
            solver="newton",
            iterations=100,
            tolerance=1e-8,
            **self._collision_options(),
            update_data_interval=1,
        )
        self.config, self.model, self.solver = config, model, solver
        self.current, self.following, self.control = (
            model.state(),
            model.state(),
            model.control(),
        )
        self.anchor = next(
            i
            for i, n in enumerate(model.body_label)
            if n.rsplit("/", 1)[-1] == "anchor"
        )
        self.payload = next(
            i
            for i, n in enumerate(model.body_label)
            if n.rsplit("/", 1)[-1] == "payload"
        )
        joint = next(
            i
            for i, n in enumerate(model.joint_label)
            if n.rsplit("/", 1)[-1] == "anchor_slide"
        )
        self.q_index = int(model.joint_q_start.numpy()[joint])
        self.qd_index = int(model.joint_qd_start.numpy()[joint])
        native = solver.mj_model
        # The direct mapping is verified independently by physical/control tests.
        # Newton exports generated actuator names; resolve through its ctrl map.
        mapping = solver.mjc_actuator_to_newton_idx.numpy()
        sources = solver.mjc_actuator_ctrl_source.numpy()
        matches = [i for i in range(native.nu) if sources[i] == 1 and mapping[i] == 0]
        if (
            len(matches) != 1
            or native.nu != 1
            or native.na
            or native.nhistory
            or native.nmocap
        ):
            raise SimulationError("Unsupported native servo construction")
        self.actuator_id = matches[0]
        self.native_effort_limit_n = float(
            native.actuator_forcerange[self.actuator_id, 1]
        )
        self.joint_id = int(native.actuator_trnid[self.actuator_id, 0])
        self.native_dof = int(native.jnt_dofadr[self.joint_id])
        self.tendon_id = int(native.tendon("line").id)
        self.tendon_type = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON)
        self.joint_type = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT)
        self.schedule_index = -1
        self.request_step_index = 0
        self.requested_velocity = 0.0
        self.applied_velocity = 0.0
        self.previous_native_time = 0.0
        self._usable = True
        newton.eval_fk(model, self.current.joint_q, self.current.joint_qd, self.current)
        solver.mj_model.opt.timestep = config.time_step_s
        self.sample = self._sample(0)

    def _model_xml(self, xml: str) -> str:
        """Keep the original model; the contact family adds its declared geometry."""
        return xml

    def _collision_options(self) -> dict[str, Any]:
        """Keep contact disabled in the original actuation and wind families."""
        return {"disable_contacts": True}

    def _control_arrays(self) -> tuple[Any, ...]:
        return (
            self.control.joint_f,
            self.control.joint_target_q,
            self.control.joint_target_qd,
            self.control.mujoco.ctrl,
        )

    def _checkpoint_compatibility(self) -> str:
        import mujoco
        import numpy as np
        import warp as wp

        versions = tuple((name, version(name)) for name, _ in _ENGINE_VERSIONS)
        if versions != _ENGINE_VERSIONS:
            raise SimulationError(
                "Actuation checkpoints require the pinned engine versions"
            )
        # MuJoCo callbacks are process-global and can introduce unowned inputs.
        for name in dir(mujoco):
            if name.startswith("get_mjcb_") and getattr(mujoco, name)() is not None:
                raise SimulationError(
                    "Actuation checkpoints require no MuJoCo callbacks"
                )
        solver = self.solver
        if solver.enable_sleeping or solver.update_data_interval != 1:
            raise SimulationError("Unsupported actuation checkpoint solver settings")
        if (
            self.config.device != "cpu"
            and solver.mjw_model.callback.control is not None
        ):
            raise SimulationError(
                "Actuation checkpoints require no MuJoCo Warp callbacks"
            )
        model_bytes = np.empty(mujoco.mj_sizeModel(solver.mj_model), dtype=np.uint8)
        mujoco.mj_saveModel(solver.mj_model, buffer=model_bytes)
        device = wp.get_device(self.config.device)
        description = {
            "config": asdict(self.config),
            "backend": backend_description(self.config),
            "versions": versions,
            "model_sha256": hashlib.sha256(model_bytes.tobytes()).hexdigest(),
            "device": str(device),
            "device_identity": device.uuid if device.is_cuda else device.name,
            "deterministic": str(solver._deterministic),
            "deterministic_max_records": solver._deterministic_max_records,
        }
        return hashlib.sha256(
            json.dumps(description, sort_keys=True).encode()
        ).hexdigest()

    def capture(self) -> ActuationCheckpoint:
        """Copy the completed boundary; never call forward dynamics or step."""
        import mujoco
        import mujoco_warp
        import numpy as np
        import warp as wp

        self._require_usable()
        compatibility = self._checkpoint_compatibility()
        solver = self.solver
        signature = int(mujoco.mjtState.mjSTATE_INTEGRATION)
        size = mujoco.mj_stateSize(solver.mj_model, signature)
        wp.synchronize_device(self.config.device)
        if self.config.device == "cpu":
            native = np.empty(size, dtype=np.float64)
            mujoco.mj_getState(solver.mj_model, solver.mj_data, native, signature)
        else:
            with wp.ScopedDevice(self.config.device):
                buffer = wp.empty((1, size), dtype=wp.float32)
                mujoco_warp.get_state(
                    solver.mjw_model, solver.mjw_data, buffer, signature
                )
                wp.synchronize_device(self.config.device)
                native = buffer.numpy().reshape(-1)
        state = _CheckpointState(
            1,
            self.config,
            compatibility,
            tuple(map(float, native)),
            tuple(map(float, self.current.joint_q.numpy())),
            tuple(map(float, self.current.joint_qd.numpy())),
            tuple(tuple(map(float, array.numpy())) for array in self._control_arrays()),
            int(solver._step),
            self.previous_native_time,
            self.sample,
            self.schedule_index,
            self.request_step_index,
            self.requested_velocity,
            self.applied_velocity,
        )
        values = (
            *state.native,
            *state.joint_q,
            *state.joint_qd,
            *(v for control in state.controls for v in control),
            state.previous_native_time,
            state.requested_velocity,
            state.applied_velocity,
        )
        if not all(map(isfinite, values)):
            raise SimulationError("Non-finite actuation checkpoint state")
        return ActuationCheckpoint(
            state, _checkpoint_digest(state), _CHECKPOINT_PROCESS, os.getpid()
        )

    def restore(self, checkpoint: ActuationCheckpoint) -> None:
        """Validate before writing; an unexpected native write failure poisons this scene."""
        import mujoco
        import mujoco_warp
        import newton
        import numpy as np
        import warp as wp

        self._require_usable()
        state = _validate_checkpoint(checkpoint)
        if (
            state.config != self.config
            or state.compatibility != self._checkpoint_compatibility()
        ):
            raise ValueError("Incompatible actuation checkpoint configuration or model")
        signature = int(mujoco.mjtState.mjSTATE_INTEGRATION)
        if (
            len(state.native) != mujoco.mj_stateSize(self.solver.mj_model, signature)
            or len(state.joint_q) != self.current.joint_q.size
            or len(state.joint_qd) != self.current.joint_qd.size
        ):
            raise ValueError("Incomplete actuation checkpoint state")
        arrays = self._control_arrays()
        if len(state.controls) != len(arrays) or any(
            len(values) != array.size
            for values, array in zip(state.controls, arrays, strict=True)
        ):
            raise ValueError("Incomplete actuation checkpoint controls")
        values = (
            *state.native,
            *state.joint_q,
            *state.joint_qd,
            *(v for channel in state.controls for v in channel),
            state.previous_native_time,
            state.requested_velocity,
            state.applied_velocity,
        )
        if not all(map(isfinite, values)):
            raise ValueError("Non-finite actuation checkpoint state")
        try:
            self.current.joint_q.assign(state.joint_q)
            self.current.joint_qd.assign(state.joint_qd)
            for array, values in zip(arrays, state.controls, strict=True):
                array.assign(values)
            # FK reconstructs endpoint body state without force evaluation.
            newton.eval_fk(
                self.model, self.current.joint_q, self.current.joint_qd, self.current
            )
            if self.config.device == "cpu":
                native: Any = np.asarray(state.native, dtype=np.float64)
                mujoco.mj_setState(
                    self.solver.mj_model, self.solver.mj_data, native, signature
                )
            else:
                with wp.ScopedDevice(self.config.device):
                    native = wp.array([state.native], dtype=wp.float32)
                    mujoco_warp.set_state(
                        self.solver.mjw_model, self.solver.mjw_data, native, signature
                    )
            wp.synchronize_device(self.config.device)
            self.solver._step = state.solver_step
            self.previous_native_time = state.previous_native_time
            self.sample = state.sample
            self.schedule_index = state.schedule_index
            self.request_step_index = state.request_step_index
            self.requested_velocity = state.requested_velocity
            self.applied_velocity = state.applied_velocity
        except Exception:
            self._usable = False
            raise

    def _require_usable(self) -> None:
        if not self._usable:
            raise SimulationError(
                "Actuation destination is unusable after a native failure"
            )

    def _select_command(self, step_index: int) -> None:
        commands = self.config.commands
        if (
            self.schedule_index + 1 < len(commands)
            and commands[self.schedule_index + 1].step_index == step_index
        ):
            self.schedule_index += 1
            command = commands[self.schedule_index]
            self.requested_velocity = command.velocity_z_world_m_s
            self.request_step_index = command.step_index
        self.applied_velocity = max(
            -_SPEED_LIMIT_M_S, min(_SPEED_LIMIT_M_S, self.requested_velocity)
        )
        self.control.mujoco.ctrl.assign([self.applied_velocity])

    def advance(self, steps: int) -> list[ActuationSample]:
        """Return the current boundary and subsequent endpoints within its budget."""
        self._require_usable()
        _validate_steps(steps, self.config.steps - self.sample.step_index)
        samples = [self.sample]
        for _ in range(steps):
            try:
                self._select_command(self.sample.step_index)
                self.current.clear_forces()
                self._apply_body_forces()
                self.solver.step(
                    self.current,
                    self.following,
                    self.control,
                    None,
                    self.config.time_step_s,
                )
                self.current, self.following = self.following, self.current
                self.sample = self._sample(self.sample.step_index + 1)
            except Exception:
                self._usable = False
                raise
            samples.append(self.sample)
        return samples

    def _apply_body_forces(self) -> None:
        """Leave external loads zero; the bounded wind scene supplies its COM load."""

    def _sample(self, step_index: int) -> ActuationSample:
        current, config, solver = self.current, self.config, self.solver
        poses = current.body_q.numpy()
        velocities = current.body_qd.numpy()
        p = [float(v) for v in poses[self.payload]]
        v = [float(v) for v in velocities[self.payload]]
        a = tuple(float(v) for v in poses[self.anchor, :3])
        av = tuple(float(v) for v in velocities[self.anchor, :3])
        q = float(current.joint_q.numpy()[self.q_index])
        qd = float(current.joint_qd.numpy()[self.qd_index])
        length = sqrt(sum((p[i] - a[i]) ** 2 for i in range(3)))
        time = step_index * config.time_step_s
        observation: dict[str, Any] = {}
        if step_index:
            if config.device == "cpu":
                data = solver.mj_data
                count = int(data.nefc)
                types, ids, forces = data.efc_type, data.efc_id, data.efc_force
                native_time = float(data.time)
                ctrl = float(data.ctrl[self.actuator_id])
                effort = float(data.actuator_force[self.actuator_id])
                generalised = float(data.qfrc_actuator[self.native_dof])
            else:
                data = solver.mjw_data
                count = int(data.nefc.numpy()[0])
                types, ids, forces = (
                    data.efc.type.numpy()[0],
                    data.efc.id.numpy()[0],
                    data.efc.force.numpy()[0],
                )
                native_time = float(data.time.numpy()[0])
                ctrl = float(data.ctrl.numpy()[0, self.actuator_id])
                effort = float(data.actuator_force.numpy()[0, self.actuator_id])
                generalised = float(data.qfrc_actuator.numpy()[0, self.native_dof])
            if not 0 <= count <= min(len(types), len(ids), len(forces)):
                raise SimulationError("Invalid native constraint row count")
            tension = sum(
                float(forces[i])
                for i in range(count)
                if types[i] == self.tendon_type and ids[i] == self.tendon_id
            )
            joint_rows = [
                float(forces[i])
                for i in range(count)
                if types[i] == self.joint_type and ids[i] == self.joint_id
            ]
            # The slide's scalar lower-limit Jacobian is +1, upper is -1.
            # Its zero margin and separated limits make input q unambiguous.
            lower = self.sample.joint_position_m < 0
            limit = sum(joint_rows) * (1 if lower else -1)
            limit_state = ("lower" if lower else "upper") if joint_rows else "none"
            force_time = (step_index - 1) * config.time_step_s
            if not isfinite(native_time) or abs(
                native_time - self.previous_native_time - config.time_step_s
            ) > 1e-6 * max(1.0, time):
                raise SimulationError(
                    f"Invalid native simulation time at step {step_index}"
                )
            self.previous_native_time = native_time
            if not all(map(isfinite, (ctrl, effort, generalised, tension, limit))):
                raise SimulationError(
                    f"Non-finite actuation force/input at {force_time} s"
                )
            if abs(effort) > self.native_effort_limit_n or any(
                f < 0 for f in joint_rows
            ):
                raise SimulationError(
                    f"Invalid native actuator/limit force at {force_time} s: actuator_effort_n={effort}, joint_rows_n={joint_rows}"
                )
            if tension <= 0:
                raise SimulationError(
                    f"Actuation left supported taut envelope at force time {force_time} s: tension_n={tension}, input_length_m={self.sample.line_length_m}",
                    unsupported_excursion=True,
                )
            observation = {
                "tension_n": tension,
                "tension_time_s": force_time,
                "loading_state": "loaded",
                "requested_velocity_z_world_m_s": self.requested_velocity,
                "applied_velocity_z_world_m_s": self.applied_velocity,
                "native_input_m_s": ctrl,
                "command_time_s": force_time,
                "request_step_index": self.request_step_index,
                "schedule_index": self.schedule_index,
                "actuator_effort_n": effort,
                "generalised_actuation_n": generalised,
                "actuator_time_s": force_time,
                "joint_limit_force_n": limit,
                "joint_limit_state": limit_state,
                "speed_limited": self.applied_velocity != self.requested_velocity,
                "effort_saturated": abs(effort) >= self.native_effort_limit_n,
            }
        if not all(map(isfinite, (*p, *v, *a, *av, q, qd, length, time))):
            raise SimulationError(f"Non-finite actuation state at {time} s")
        if (
            not 1.0 < length < 1.005
            or abs(q) > 0.102
            or abs(qd) > 0.2
            or sqrt(sum(x * x for x in v[:3])) > 0.3
        ):
            raise SimulationError(
                f"Actuation left supported taut/travel envelope at {time} s: line_length_m={length}, joint_position_m={q}, joint_velocity_m_s={qd}",
                unsupported_excursion=True,
            )
        # Both attachments are at the body centres of mass. World +Z is up.
        horizontal = hypot(p[0] - a[0], p[1] - a[1])
        polar_angle = atan2(horizontal, a[2] - p[2])
        if polar_angle > _MAX_POLAR_ANGLE_RAD:
            raise SimulationError(
                f"Actuation left supported taut/travel envelope at {time} s: "
                f"line_length_m={length}, joint_position_m={q}, joint_velocity_m_s={qd}, "
                f"polar_angle_rad={polar_angle} exceeds {_MAX_POLAR_ANGLE_RAD} rad",
                unsupported_excursion=True,
            )
        return ActuationSample(
            step_index,
            time,
            (p[0], p[1], p[2]),
            (p[6], p[3], p[4], p[5]),
            (v[0], v[1], v[2]),
            (v[3], v[4], v[5]),
            (a[0], a[1], a[2]),
            (av[0], av[1], av[2]),
            q,
            qd,
            length,
            "extended" if length > 1 + 1e-6 else "boundary",
            **observation,
        )


def _probe_trajectories(
    config: ActuationConfig,
    snapshot_step: int,
    destination: str,
) -> tuple[
    list[ActuationSample], list[ActuationSample], list[ActuationSample], dict[str, Any]
]:
    """Scene-owned probe with a test-only, real command-driven divergent history."""
    progress = _progress()
    progress.stage = "reference construction"
    source = _ActuationScene(config)
    with _observing("reference", source):
        reference = source.advance(snapshot_step)
        progress.stage = "capture"
        checkpoint = source.capture()
        progress.checkpoint_step = source.sample.step_index
        progress.stage = "reference advance"
        reference.extend(source.advance(config.steps - snapshot_step)[1:])
    progress.stage = "replay construction"
    replay = simulate_actuation(config)
    progress.stage = "destination construction"
    target = _ActuationScene(config)
    with _observing("destination", target):
        history_steps = min(100, config.steps)
        first_request = (
            config.commands[0].velocity_z_world_m_s
            if config.commands and config.commands[0].step_index == 0
            else 0.0
        )
        divergent_speed = -0.05 if first_request > 0 else 0.05
        history_commands: tuple[VelocityCommand, ...] = (
            VelocityCommand(0, divergent_speed),
        )
        if history_steps > 50:
            history_commands += (VelocityCommand(50, -divergent_speed),)
        if destination == "divergent":
            progress.stage = "destination drive"
            # Private diagnostic only: the public checkpoint configuration is fixed.
            target.config = replace(config, commands=history_commands)
            target.advance(history_steps)
            target.config = config
    progress.stage = "restore"
    target.restore(checkpoint)
    with _observing("restored", target):
        restored = target.advance(config.steps - snapshot_step)
    progress.stage = "provenance"
    provenance = {
        "representation": "actuation-native-integration-v1",
        "compatibility_sha256": checkpoint._state.compatibility,
        "versions": dict(_ENGINE_VERSIONS),
        "native_dtype": "float64" if config.device == "cpu" else "float32",
        "native_time_s": checkpoint._state.previous_native_time,
        "solver_step": checkpoint._state.solver_step,
        "schedule_index": checkpoint._state.schedule_index,
        "next_command_step": next(
            (c.step_index for c in config.commands if c.step_index >= snapshot_step),
            None,
        ),
        "lifetime": "originating process; same explicit device and immutable model/settings/schedule",
        "capture_boundary": "integration, Newton transfer/FK, swap, clock validation and sampling complete; next command not selected",
        "boundary_sample": "included; cached command and forces retain original input-stage times",
        "destination": destination,
        "divergent_history": {
            "steps": history_steps,
            "commands": [asdict(c) for c in history_commands],
        }
        if destination == "divergent"
        else None,
        "schedule_policy": "restore the original schedule and remaining episode; no alternate future API",
    }
    return reference, replay, restored, provenance
