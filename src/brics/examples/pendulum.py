"""Fixed-anchor, COM-attached pendulum with declared numerical compliance.

The taut release and shallow slack families have separate numerical bounds. See
``docs/examples/pendulum.md`` for the compliance reference and acceptance limits.
"""

import hashlib
import json
import os
import re
from dataclasses import asdict, dataclass, field
from importlib.metadata import version
from math import atan2, cos, isfinite, sin, sqrt
from typing import Any, Literal

from brics._probe_progress import _observing, _progress
from brics._validation import _real_float
from brics.examples.free_fall import SimulationError

_INITIAL_EXTENSION_M = 0.0004
_SOLREF = (0.02, 1.0)
_SOLIMP = (0.9, 0.95, 0.001, 0.5, 2.0)
_GEOMETRY_TOLERANCE_M = 1e-6
_CHECKPOINT_PROCESS = object()
_ENGINE_VERSIONS = (
    ("newton", "1.6.1"),
    ("warp-lang", "1.17.0"),
    ("mujoco", "3.12.0"),
    ("mujoco-warp", "3.12.0"),
)


@dataclass(frozen=True, slots=True)
class PendulumConfig:
    """Validated SI inputs for the bounded suspension reference (world +Z up).

    The fixed anchor is the world origin. The rigid payload has a COM attachment
    and starts in the XZ plane, by default at rest with 0.4 mm preload.
    This geometric preload is not a measured initial force. No warm-up is hidden.
    Orientation starts at identity and has no influence on COM dynamics.
    Validation needs no engine and does not establish device availability.
    Real physical inputs are stored as plain floats for the engine and records.

    Attributes:
        nominal_length_m: Fixed tendon upper limit, from 0.5 to 2 m inclusive.
            The solver permits numerical extension; this is not an elastic rope
            material specification or an exactly inextensible line.
        mass_kg: Payload mass, from 0.5 to 2 kg inclusive. Spherical inertia is
            0.004 * mass_kg kg m² about the COM in body axes.
        initial_angle_rad: Signed angle from downward vertical towards +X,
            in [-0.05, 0.05] rad. Zero is vertical; with the default preload
            and zero initial speed it requests a static hang.
        gravity_z_m_s2: Constant world-Z gravity, in [-20, -1] m/s².
        time_step_s: Fixed physics step, in [0.001, 0.004] s for the default
            preloaded release, or [0.00025, 0.0005] s for transition inputs.
        steps: Non-negative integer step count, excluding booleans. Total
            duration must not exceed 6 s for the default preloaded release or
            0.2 s for transition inputs. Zero returns only the initial state.
        device: Explicit ``cpu`` or ``cuda:N``; unavailable devices fail without
            fallback. CPU uses MuJoCo C; CUDA uses MuJoCo Warp through Newton.
        initial_extension_m: Signed initial radius minus nominal length, in
            [-0.01, 0.0004] m. Negative means geometric slack. Changing this
            preload or the initial speed selects the narrower transition family:
            nominal length 1 m, gravity -9.81 m/s², shorter steps and duration.
        initial_radial_velocity_m_s: Initial COM speed along the outward radial
            direction, in [-0.08, 0.08] m/s. Negative moves towards the anchor.
            Tangential and angular velocities remain zero.

    Raises:
        TypeError: For non-real physical inputs, booleans or non-integer steps.
        ValueError: For non-finite inputs, values outside the envelope or an
            invalid device name. These conservative bounds limit this reference;
            wider parameters and longer runs require additional validation.
    """

    nominal_length_m: float = 1.0
    mass_kg: float = 1.0
    initial_angle_rad: float = 0.05
    gravity_z_m_s2: float = -9.81
    time_step_s: float = 0.002
    steps: int = 3000
    device: str = "cuda:0"
    initial_extension_m: float = _INITIAL_EXTENSION_M
    initial_radial_velocity_m_s: float = 0.0

    def __post_init__(self) -> None:
        for name, lower, upper in (
            ("nominal_length_m", 0.5, 2.0),
            ("mass_kg", 0.5, 2.0),
            ("initial_angle_rad", -0.05, 0.05),
            ("gravity_z_m_s2", -20.0, -1.0),
            ("initial_extension_m", -0.01, _INITIAL_EXTENSION_M),
            ("initial_radial_velocity_m_s", -0.08, 0.08),
        ):
            value = _real_float(getattr(self, name), name)
            object.__setattr__(self, name, value)
            if not isfinite(value) or not lower <= value <= upper:
                raise ValueError(f"{name} must be finite and in [{lower}, {upper}]")
        object.__setattr__(
            self, "time_step_s", _real_float(self.time_step_s, "time_step_s")
        )
        lower, upper = (0.001, 0.004) if self._is_taut_release else (0.00025, 0.0005)
        if not isfinite(self.time_step_s) or not lower <= self.time_step_s <= upper:
            raise ValueError(f"time_step_s must be finite and in [{lower}, {upper}]")
        if not self._is_taut_release and (
            self.nominal_length_m != 1.0 or self.gravity_z_m_s2 != -9.81
        ):
            raise ValueError(
                "Transition inputs require nominal_length_m=1 and gravity_z_m_s2=-9.81"
            )
        if isinstance(self.steps, bool) or not isinstance(self.steps, int):
            raise TypeError("steps must be an integer")
        duration = 6.0 if self._is_taut_release else 0.2
        if not 0 <= self.steps <= duration / self.time_step_s:
            raise ValueError(
                f"steps must be non-negative with duration at most {duration:g} s"
            )
        if not isinstance(self.device, str) or not re.fullmatch(
            r"cpu|cuda:[0-9]+", self.device
        ):
            raise ValueError("device must be 'cpu' or explicit 'cuda:N'")

    @property
    def _is_taut_release(self) -> bool:
        return (
            self.initial_extension_m == _INITIAL_EXTENSION_M
            and self.initial_radial_velocity_m_s == 0.0
        )


@dataclass(frozen=True, slots=True)
class PendulumSample:
    """Copied, immutable state and native force with separate evaluation times.

    All vectors are tuples in a right-handed world frame, +Z up, with the anchor
    at the origin. Pose and velocity refer to the payload COM at ``time_s``.

    Attributes:
        step_index: Completed physics steps; zero for the initial sample.
        time_s: Endpoint simulation time, step_index * time_step_s, in seconds.
        position_world_m: COM position (x, y, z), in metres.
        rotation_world_wxyz: Dimensionless unit quaternion (w, x, y, z), rotating
            body-local vectors into the world frame. Converted from Newton xyzw.
        velocity_world_m_s: COM linear velocity (x, y, z), in metres per second.
        angular_velocity_world_rad_s: World angular velocity (x, y, z), rad/s.
        line_length_m: Endpoint anchor-to-COM distance, including compliance.
        tension_n: Actual named upper-limit tendon multiplier, tensile-positive
            in newtons, without clipping. None initially: no force was evaluated.
        tension_time_s: Input-stage time for the preceding integration interval,
            (step_index - 1) * time_step_s. None for the initial sample. This
            force is not an endpoint force or a measured physical rope load.
        geometry_state: Endpoint geometry: slack below nominal minus 1 µm,
            extended above nominal plus 1 µm, otherwise boundary. The band
            only labels geometry, without changing solver activation. No
            hysteresis. None is allowed for legacy manually constructed samples;
            the scene always supplies this field, including the initial sample.
        loading_state: Loaded for strictly positive native tension, unloaded
            for zero, unavailable initially. Evaluated at tension_time_s,
            independently of endpoint geometry. No force threshold or clipping.
    """

    step_index: int
    time_s: float
    position_world_m: tuple[float, float, float]
    rotation_world_wxyz: tuple[float, float, float, float]
    velocity_world_m_s: tuple[float, float, float]
    angular_velocity_world_rad_s: tuple[float, float, float]
    line_length_m: float
    tension_n: float | None
    tension_time_s: float | None
    geometry_state: Literal["slack", "boundary", "extended"] | None = None
    loading_state: Literal["loaded", "unloaded"] | None = None


@dataclass(frozen=True, slots=True)
class _CheckpointState:
    revision: int
    config: PendulumConfig
    compatibility: str
    native: tuple[float, ...]
    joint_q: tuple[float, ...]
    joint_qd: tuple[float, ...]
    controls: tuple[tuple[float, ...], ...]
    solver_step: int
    previous_native_time: float
    sample: PendulumSample


@dataclass(frozen=True, slots=True)
class PendulumCheckpoint:
    """Opaque, immutable in-memory snapshot produced by ``capture_pendulum``.

    Owns copied host values; advancing or destroying a source/destination cannot
    change it. Valid only in its originating process, on the same explicit device,
    pinned engine versions, procedural model/settings and original configuration.
    Native handles are not exposed. Persistence and concurrent stepping are not
    supported. Private fields and direct construction are not an interchange API.

    Attributes:
        sample: Captured endpoint and cached preceding-stage native tension.
            Step zero retains unavailable force. Reading never evaluates physics.
        config: Original configuration, including family and total step budget.
    """

    _state: _CheckpointState = field(repr=False)
    _digest: str = field(repr=False)
    _process: object = field(repr=False)
    _pid: int = field(repr=False)

    @property
    def sample(self) -> PendulumSample:
        """Return the immutable captured observation without native evaluation."""
        return self._state.sample

    @property
    def config(self) -> PendulumConfig:
        """Return the original episode configuration and unchanged budget."""
        return self._state.config

    def __reduce__(self) -> Any:
        raise TypeError(
            "Pendulum checkpoints are in-memory only; persistence is unsupported"
        )


def _checkpoint_digest(state: _CheckpointState) -> str:
    return hashlib.sha256(repr(state).encode()).hexdigest()


def _validate_checkpoint(checkpoint: PendulumCheckpoint) -> _CheckpointState:
    if not isinstance(checkpoint, PendulumCheckpoint):
        raise TypeError("checkpoint must be a PendulumCheckpoint")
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


def capture_pendulum(config: PendulumConfig, step_index: int) -> PendulumCheckpoint:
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
    if not isinstance(config, PendulumConfig):
        raise TypeError("config must be a PendulumConfig")
    _validate_steps(step_index, config.steps)
    scene = _PendulumScene(config)
    scene.advance(step_index)
    return scene.capture()


def continue_pendulum(
    checkpoint: PendulumCheckpoint,
    *,
    steps: int | None = None,
) -> list[PendulumSample]:
    """Restore into a fresh compatible destination and return absolute samples.

    Args:
        checkpoint: Snapshot returned by this scene in the current process.
        steps: Number of additional steps, or None for the remaining original
            budget. Zero returns just the checkpoint observation.

    Returns:
        A caller-owned list beginning with the captured sample. To join to a
        prefix, omit either its final sample or this first sample. Time and step
        indices never restart, and initial-condition family never changes.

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
    scene = _PendulumScene(state.config)
    scene.restore(checkpoint)
    return scene.advance(count)


def _validate_steps(steps: int, remaining: int) -> None:
    if isinstance(steps, bool) or not isinstance(steps, int):
        raise TypeError("steps must be an integer")
    if not 0 <= steps <= remaining:
        raise ValueError("Continuation exceeds the original episode step budget")


def _probe_trajectories(
    config: PendulumConfig,
    snapshot_step: int,
    destination: str,
) -> tuple[
    list[PendulumSample], list[PendulumSample], list[PendulumSample], dict[str, Any]
]:
    """Scene-owned execution, including the declared test-only divergent history."""
    progress = _progress()
    progress.stage = "reference construction"
    source = _PendulumScene(config)
    with _observing("reference", source):
        reference = source.advance(snapshot_step)
        progress.stage = "capture"
        checkpoint = source.capture()
        progress.checkpoint_step = source.sample.step_index
        progress.stage = "reference advance"
        reference.extend(source.advance(config.steps - snapshot_step)[1:])
    progress.stage = "replay construction"
    replay = simulate_pendulum(config)
    progress.stage = "destination construction"
    target = _PendulumScene(config)
    with _observing("destination", target):
        if destination == "divergent":
            progress.stage = "destination drive"
            import newton

            # Diagnostic excitation only. It is not a public force/command API and
            # changes neither model settings nor the continuation being compared.
            velocity = target.current.joint_qd.numpy()
            velocity[0] += 0.02
            target.current.joint_qd.assign(velocity)
            newton.eval_fk(
                target.model,
                target.current.joint_q,
                target.current.joint_qd,
                target.current,
            )
            target.sample = target._sample(0)
            target.advance(min(37, config.steps))
    progress.stage = "restore"
    target.restore(checkpoint)
    with _observing("restored", target):
        restored = target.advance(config.steps - snapshot_step)
    progress.stage = "provenance"
    provenance = {
        "representation": "pendulum-native-integration-v1",
        "compatibility_sha256": checkpoint._state.compatibility,
        "versions": dict(_ENGINE_VERSIONS),
        "native_dtype": "float64" if config.device == "cpu" else "float32",
        "native_time_s": checkpoint._state.previous_native_time,
        "solver_step": checkpoint._state.solver_step,
        "lifetime": "originating process; same device and unmodified construction/settings",
        "capture_boundary": "integration, Newton transfer/FK, swap, clock validation and sampling complete",
        "boundary_sample": "included; cached force retains its original evaluation time",
        "destination": destination,
        "divergent_history": (
            "initial world-X velocity +0.02 m/s, then min(37, original steps) real steps"
            if destination == "divergent"
            else None
        ),
    }
    return reference, replay, restored, provenance


def backend_description(config: PendulumConfig) -> dict[str, Any]:
    """Return fresh scene-owned solver, timing and model facts for a run record.

    Args:
        config: Validated scene inputs, including the explicit execution device.
    """
    if not isinstance(config, PendulumConfig):
        raise TypeError("config must be a PendulumConfig")
    return {
        "engine": "newton",
        "solver": "SolverMuJoCo",
        "execution": "MuJoCo C" if config.device == "cpu" else "MuJoCo Warp",
        "integrator": "implicitfast",
        "constraint_solver": "newton",
        "iterations": 100,
        "tolerance": 1e-8,
        "update_data_interval": 1,
        "solreflimit": list(_SOLREF),
        "solimplimit": list(_SOLIMP),
        "tendon_name": "line",
        "tendon_range_m": [0.0, config.nominal_length_m],
        "tendon_stiffness_n_m": 0.0,
        "tendon_damping_n_s_m": 0.0,
        "tendon_frictionloss_n": 0.0,
        "tendon_margin_m": 0.0,
        "initial_extension_m": config.initial_extension_m,
        "initial_velocity": "outward radial COM speed; zero tangential/angular; no warm-up",
        "initial_radial_velocity_m_s": config.initial_radial_velocity_m_s,
        "attachment": "payload COM",
        "anchor_position_world_m": [0.0, 0.0, 0.0],
        "payload_inertia_diagonal_kg_m2": [0.004 * config.mass_kg] * 3,
        "world_up_axis": "+Z",
        "rotation_convention": "body-to-world, scalar-first w,x,y,z",
        "tension_source": "native efc_force: tendon-limit type and named tendon ID",
        "tension_timing": "preceding interval input stage; unavailable initially",
        "ground_contact": False,
        "drag": False,
        "geometry_tolerance_m": _GEOMETRY_TOLERANCE_M,
        "geometry_timing": "endpoint; slack/boundary/extended; no hysteresis",
        "loading_timing": "tension_time_s; positive loaded, zero unloaded, initially unavailable",
        "limit_damping": "unilateral constraint regularisation only; not material damping",
        "supported_envelope": (
            "fixed anchor; taut release from rest; at most 6 s"
            if config._is_taut_release
            else "fixed anchor; shallow transitions; 1 m, -9.81 m/s2; at most 0.2 s"
        ),
    }


def simulate_pendulum(config: PendulumConfig) -> list[PendulumSample]:
    """Simulate a fresh suspension and return initial plus endpoint samples.

    Owns model construction and all stepping. Optional imports occur here;
    neither configuration nor ordinary package imports require the engine.
    No native objects escape. Unexpected backend failures retain their traceback.

    Args:
        config: Validated physical inputs and explicit CPU or CUDA device.

    Returns:
        A new, caller-owned list of steps + 1 immutable samples. Scalars and
        tuples are copied from the engine before its state buffers are reused.
        Returns no partial trajectory after a failure.

    Raises:
        TypeError: If config is not a PendulumConfig.
        SimulationError: For a missing dependency/device, non-finite state or
            force, invalid native timing, compression, force in demonstrable
            slack, or departure from the selected operating envelope.
    """
    scene = _PendulumScene(config)
    with _observing("replay", scene):
        return scene.advance(config.steps)


class _PendulumScene:
    """Own one bounded episode; sample reads never evaluate or advance physics."""

    def __init__(self, config: PendulumConfig) -> None:
        if not isinstance(config, PendulumConfig):
            raise TypeError("config must be a PendulumConfig")
        try:
            import mujoco
            import mujoco_warp  # noqa: F401 -- verify the complete optional runtime
            import newton
            import warp as wp
        except ModuleNotFoundError as error:
            if error.name not in {"newton", "warp", "mujoco", "mujoco_warp"}:
                raise
            raise SimulationError(
                "Pendulum requires Newton, Warp, MuJoCo and MuJoCo Warp. Install "
                "'brics[newton]' or run 'uv sync --locked --extra newton --group dev'."
            ) from error
        available = {str(item) for item in wp.get_devices()}
        if config.device not in available:
            raise SimulationError(
                f"Requested device {config.device!r} is unavailable. Available devices: "
                f"{', '.join(sorted(available)) or 'none'}. No automatic fallback."
            )

        radius = config.nominal_length_m + config.initial_extension_m
        x = radius * sin(config.initial_angle_rad)
        z = -radius * cos(config.initial_angle_rad)
        inertia = 0.004 * config.mass_kg
        builder = newton.ModelBuilder(
            up_axis=newton.Axis.Z, gravity=(0.0, 0.0, config.gravity_z_m_s2)
        )
        builder.add_mjcf(f"""
        <mujoco model="brics_pendulum">
          <option gravity="0 0 {config.gravity_z_m_s2}"/>
          <worldbody>
            <body name="anchor"><site name="anchor_site" pos="0 0 0"/></body>
            <body name="payload" pos="{x} 0 {z}">
              <freejoint name="payload_free"/>
              <inertial pos="0 0 0" mass="{config.mass_kg}"
                        diaginertia="{inertia} {inertia} {inertia}"/>
              <site name="payload_site" pos="0 0 0"/>
            </body>
          </worldbody>
          <tendon>
            <spatial name="line" limited="true" range="0 {config.nominal_length_m}"
                     stiffness="0" damping="0" frictionloss="0" margin="0"
                     solreflimit="{" ".join(map(str, _SOLREF))}"
                     solimplimit="{" ".join(map(str, _SOLIMP))}">
              <site site="anchor_site"/><site site="payload_site"/>
            </spatial>
          </tendon>
        </mujoco>
        """)
        payload = next(
            i
            for i, label in enumerate(builder.body_label)
            if label.rsplit("/", 1)[-1] == "payload"
        )
        model = builder.finalize(device=config.device)
        solver = newton.solvers.SolverMuJoCo(
            model,
            use_mujoco_cpu=config.device == "cpu",
            integrator="implicitfast",
            solver="newton",
            iterations=100,
            tolerance=1e-8,
            disable_contacts=True,
            update_data_interval=1,
        )
        tendon_id = int(solver.mj_model.tendon("line").id)
        limit_type = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON)
        current, following = model.state(), model.state()
        control = model.control()
        speed = config.initial_radial_velocity_m_s
        current.joint_qd.assign(
            [
                speed * sin(config.initial_angle_rad),
                0.0,
                -speed * cos(config.initial_angle_rad),
                0.0,
                0.0,
                0.0,
            ]
        )
        newton.eval_fk(model, current.joint_q, current.joint_qd, current)

        self.config = config
        self.model, self.solver = model, solver
        self.current, self.following, self.control = current, following, control
        self.payload, self.tendon_id, self.limit_type = payload, tendon_id, limit_type
        self.previous_native_time = 0.0
        self.sample = self._sample(0)
        self._usable = True
        # step() writes this same setting; fixing it now also makes the model
        # compatibility signature independent of whether any step has completed.
        self.solver.mj_model.opt.timestep = config.time_step_s

    def _checkpoint_compatibility(self) -> str:
        import mujoco
        import numpy as np
        import warp as wp

        versions = tuple((name, version(name)) for name, _ in _ENGINE_VERSIONS)
        if versions != _ENGINE_VERSIONS:
            raise SimulationError(
                "Suspension checkpoints require the pinned engine versions"
            )
        # MuJoCo callbacks are process-global and can introduce unowned inputs.
        for name in dir(mujoco):
            if name.startswith("get_mjcb_") and getattr(mujoco, name)() is not None:
                raise SimulationError(
                    "Suspension checkpoints require no MuJoCo callbacks"
                )
        solver = self.solver
        if solver.enable_sleeping or solver.update_data_interval != 1:
            raise SimulationError("Unsupported suspension checkpoint solver settings")
        if (
            self.config.device != "cpu"
            and solver.mjw_model.callback.control is not None
        ):
            raise SimulationError(
                "Suspension checkpoints require no MuJoCo Warp callbacks"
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

    def capture(self) -> PendulumCheckpoint:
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
            tuple(
                tuple(map(float, getattr(self.control, name).numpy()))
                for name in ("joint_f", "joint_target_q", "joint_target_qd")
            ),
            int(solver._step),
            self.previous_native_time,
            self.sample,
        )
        values = (
            *state.native,
            *state.joint_q,
            *state.joint_qd,
            *(v for control in state.controls for v in control),
            state.previous_native_time,
        )
        if not all(map(isfinite, values)):
            raise SimulationError("Non-finite suspension checkpoint state")
        return PendulumCheckpoint(
            state, _checkpoint_digest(state), _CHECKPOINT_PROCESS, os.getpid()
        )

    def restore(self, checkpoint: PendulumCheckpoint) -> None:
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
            raise ValueError(
                "Incompatible suspension checkpoint configuration or model"
            )
        signature = int(mujoco.mjtState.mjSTATE_INTEGRATION)
        if (
            len(state.native) != mujoco.mj_stateSize(self.solver.mj_model, signature)
            or len(state.joint_q) != self.current.joint_q.size
            or len(state.joint_qd) != self.current.joint_qd.size
        ):
            raise ValueError("Incomplete suspension checkpoint state")
        try:
            self.current.joint_q.assign(state.joint_q)
            self.current.joint_qd.assign(state.joint_qd)
            for name, values in zip(
                ("joint_f", "joint_target_q", "joint_target_qd"),
                state.controls,
                strict=True,
            ):
                getattr(self.control, name).assign(values)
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
        except Exception:
            self._usable = False
            raise

    def _require_usable(self) -> None:
        if not self._usable:
            raise SimulationError(
                "Suspension destination is unusable after a native failure"
            )

    def advance(self, steps: int) -> list[PendulumSample]:
        """Return the current boundary and each subsequent completed endpoint."""
        self._require_usable()
        _validate_steps(steps, self.config.steps - self.sample.step_index)
        samples = [self.sample]
        for _ in range(steps):
            try:
                self.current.clear_forces()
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

    def _sample(self, step_index: int) -> PendulumSample:
        config, current, solver = self.config, self.current, self.solver
        payload, tendon_id, limit_type = self.payload, self.tendon_id, self.limit_type
        pose = [float(value) for value in current.body_q.numpy()[payload]]
        velocity = [float(value) for value in current.body_qd.numpy()[payload]]
        time_s = step_index * config.time_step_s
        length = sqrt(sum(value**2 for value in pose[:3]))
        tension, tension_time = None, None
        if step_index:
            if config.device == "cpu":
                data = solver.mj_data
                count = int(data.nefc)
                types, ids, forces = data.efc_type, data.efc_id, data.efc_force
                native_time = float(data.time)
            else:
                data = solver.mjw_data
                count = int(data.nefc.numpy()[0])
                types = data.efc.type.numpy()[0]
                ids = data.efc.id.numpy()[0]
                forces = data.efc.force.numpy()[0]
                native_time = float(data.time.numpy()[0])
            if not 0 <= count <= min(len(types), len(ids), len(forces)):
                raise SimulationError("Invalid native constraint row count")
            tension = sum(
                float(forces[i])
                for i in range(count)
                if types[i] == limit_type and ids[i] == tendon_id
            )
            tension_time = (step_index - 1) * config.time_step_s
            # MJWarp accumulates time in float32. Check each increment (within
            # a few float32 ULPs), not cumulative drift against a float64 clock.
            # Taut: <=6 us at 6 s; transitions: <=1 us at 0.2 s. Both are
            # below their respective minimum steps (1 ms and 0.25 ms).
            if not isfinite(native_time) or abs(
                native_time - self.previous_native_time - config.time_step_s
            ) > 1e-6 * max(1.0, time_s):
                raise SimulationError(
                    f"Invalid native simulation time at step {step_index}"
                )
            self.previous_native_time = native_time
        values = [*pose, *velocity, time_s, length]
        if tension is not None:
            values.append(tension)
        if tension_time is not None:
            values.append(tension_time)
        if not all(map(isfinite, values)):
            raise SimulationError(f"Non-finite pendulum result at time {time_s} s")
        if config._is_taut_release and (
            length <= config.nominal_length_m or (tension is not None and tension <= 0)
        ):
            raise SimulationError(
                f"Pendulum left the supported taut envelope at time {time_s} s: "
                f"line_length_m={length}, tension_n={tension}"
            )
        if tension is not None and tension < 0:
            raise SimulationError(
                f"Compressive native tension at {tension_time} s: tension_n={tension}"
            )
        if not config._is_taut_release:
            if (
                not 0.9 * config.nominal_length_m
                <= length
                <= config.nominal_length_m + 0.01
                or sqrt(sum(v * v for v in velocity[:3])) > 1.0
                or abs(atan2(sqrt(pose[0] ** 2 + pose[1] ** 2), -pose[2])) > 0.1
            ):
                raise SimulationError(
                    f"Pendulum left the supported transition envelope at {time_s} s: "
                    f"line_length_m={length}, velocity_world_m_s={velocity[:3]}"
                )
            if (
                step_index
                and self.sample.line_length_m
                < config.nominal_length_m - _GEOMETRY_TOLERANCE_M
                and tension != 0
            ):
                raise SimulationError(
                    f"Native tension in geometric slack at {tension_time} s: "
                    f"line_length_m={self.sample.line_length_m}, tension_n={tension}"
                )
        extension = length - config.nominal_length_m
        geometry: Literal["slack", "boundary", "extended"] = (
            "slack"
            if extension < -_GEOMETRY_TOLERANCE_M
            else "extended"
            if extension > _GEOMETRY_TOLERANCE_M
            else "boundary"
        )
        return PendulumSample(
            step_index,
            time_s,
            (pose[0], pose[1], pose[2]),
            (pose[6], pose[3], pose[4], pose[5]),
            (velocity[0], velocity[1], velocity[2]),
            (velocity[3], velocity[4], velocity[5]),
            length,
            tension,
            tension_time,
            geometry,
            None if tension is None else "loaded" if tension > 0 else "unloaded",
        )
