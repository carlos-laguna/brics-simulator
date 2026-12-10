"""Fixed-anchor, COM-attached pendulum with declared numerical compliance.

Only the small, taut release-from-rest envelope is supported. See
``docs/examples/pendulum.md`` for the compliance reference and acceptance limits.
"""

import re
from dataclasses import dataclass
from math import cos, isfinite, sin, sqrt
from numbers import Real
from typing import Any

from brics.examples.free_fall import SimulationError

_INITIAL_EXTENSION_M = 0.0004
_SOLREF = (0.02, 1.0)
_SOLIMP = (0.9, 0.95, 0.001, 0.5, 2.0)


@dataclass(frozen=True, slots=True)
class PendulumConfig:
    """Validated SI inputs for the bounded taut reference (world +Z up).

    The fixed anchor is the world origin. The rigid payload has a COM attachment
    and starts at rest in the XZ plane, at nominal length plus 0.4 mm preload.
    This geometric preload is not a measured initial force. No warm-up is hidden.
    Orientation starts at identity and has no influence on COM dynamics.
    Validation needs no engine and does not establish device availability.

    Attributes:
        nominal_length_m: Fixed tendon upper limit, from 0.5 to 2 m inclusive.
            The solver permits numerical extension; this is not an elastic rope
            material specification or an exactly inextensible line.
        mass_kg: Payload mass, from 0.5 to 2 kg inclusive. Spherical inertia is
            0.004 * mass_kg kg m² about the COM in body axes.
        initial_angle_rad: Signed angle from downward vertical towards +X,
            in [-0.05, 0.05] rad. Zero requests a static hang.
        gravity_z_m_s2: Constant world-Z gravity, in [-20, -1] m/s².
        time_step_s: Fixed physics step, in [0.001, 0.004] s.
        steps: Non-negative integer step count, excluding booleans. Total
            duration must not exceed 6 s. Zero returns only the initial state.
        device: Explicit ``cpu`` or ``cuda:N``; unavailable devices fail without
            fallback. CPU uses MuJoCo C; CUDA uses MuJoCo Warp through Newton.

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

    def __post_init__(self) -> None:
        for name, lower, upper in (
            ("nominal_length_m", 0.5, 2.0),
            ("mass_kg", 0.5, 2.0),
            ("initial_angle_rad", -0.05, 0.05),
            ("gravity_z_m_s2", -20.0, -1.0),
            ("time_step_s", 0.001, 0.004),
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, Real):
                raise TypeError(f"{name} must be a real number, excluding booleans")
            if not isfinite(value) or not lower <= value <= upper:
                raise ValueError(f"{name} must be finite and in [{lower}, {upper}]")
        if isinstance(self.steps, bool) or not isinstance(self.steps, int):
            raise TypeError("steps must be an integer")
        if not 0 <= self.steps <= 6.0 / self.time_step_s:
            raise ValueError("steps must be non-negative with duration at most 6 s")
        if not isinstance(self.device, str) or not re.fullmatch(
            r"cpu|cuda:[0-9]+", self.device
        ):
            raise ValueError("device must be 'cpu' or explicit 'cuda:N'")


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
        "initial_extension_m": _INITIAL_EXTENSION_M,
        "initial_velocity": "zero linear and angular velocity; no warm-up",
        "attachment": "payload COM",
        "anchor_position_world_m": [0.0, 0.0, 0.0],
        "payload_inertia_diagonal_kg_m2": [0.004 * config.mass_kg] * 3,
        "world_up_axis": "+Z",
        "rotation_convention": "body-to-world, scalar-first w,x,y,z",
        "tension_source": "native efc_force: tendon-limit type and named tendon ID",
        "tension_timing": "preceding interval input stage; unavailable initially",
        "ground_contact": False,
        "drag": False,
        "supported_envelope": "fixed anchor; taut release from rest; at most 6 s",
    }


def simulate_pendulum(config: PendulumConfig) -> list[PendulumSample]:
    """Simulate a fresh taut pendulum and return initial plus endpoint samples.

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
            force, invalid native timing, or departure from the taut envelope.
    """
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

    radius = config.nominal_length_m + _INITIAL_EXTENSION_M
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
    newton.eval_fk(model, current.joint_q, current.joint_qd, current)
    previous_native_time = 0.0

    def sample(step_index: int) -> PendulumSample:
        nonlocal previous_native_time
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
            # At <=6 s this is <=6 us, well below the minimum 1 ms step.
            if not isfinite(native_time) or abs(
                native_time - previous_native_time - config.time_step_s
            ) > 1e-6 * max(1.0, time_s):
                raise SimulationError(
                    f"Invalid native simulation time at step {step_index}"
                )
            previous_native_time = native_time
        values = [*pose, *velocity, time_s, length]
        if tension is not None:
            values.extend((tension, tension_time))
        if not all(map(isfinite, values)):
            raise SimulationError(f"Non-finite pendulum result at time {time_s} s")
        if length <= config.nominal_length_m or (tension is not None and tension <= 0):
            raise SimulationError(
                f"Pendulum left the supported taut envelope at time {time_s} s: "
                f"line_length_m={length}, tension_n={tension}"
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
        )

    samples = [sample(0)]
    for step_index in range(1, config.steps + 1):
        current.clear_forces()
        solver.step(current, following, control, None, config.time_step_s)
        current, following = following, current
        samples.append(sample(step_index))
    return samples
