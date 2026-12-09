"""Headless Newton reference experiment for a rigid body in uniform gravity."""

import re
from dataclasses import dataclass
from math import isfinite


class SimulationError(RuntimeError):
    """An expected dependency, device or numerical failure prevented a valid run."""


@dataclass(frozen=True, slots=True)
class FreeFallConfig:
    """Validated free-fall inputs in SI units and world coordinates (positive Z up).

    Device selection is explicit: ``cpu`` or a CUDA ordinal such as ``cuda:0``.
    Validation does not import the engine or establish device availability.
    """

    initial_height_m: float = 1.0
    initial_velocity_z_m_s: float = 0.0
    gravity_z_m_s2: float = -9.81
    time_step_s: float = 0.01
    steps: int = 40
    device: str = "cuda:0"

    def __post_init__(self) -> None:
        if isinstance(self.steps, bool) or not isinstance(self.steps, int):
            raise TypeError("steps must be an integer")
        if self.steps < 0:
            raise ValueError("steps must be non-negative")
        if not isfinite(self.time_step_s) or self.time_step_s <= 0:
            raise ValueError("time_step_s must be finite and positive")
        if not all(
            map(
                isfinite,
                (
                    self.initial_height_m,
                    self.initial_velocity_z_m_s,
                    self.gravity_z_m_s2,
                ),
            )
        ):
            raise ValueError(
                "initial height, initial velocity and gravity must be finite"
            )
        if not isinstance(self.device, str) or not re.fullmatch(
            r"cpu|cuda:[0-9]+", self.device
        ):
            raise ValueError(
                "device must be 'cpu' or an explicit CUDA device, e.g. 'cuda:0'"
            )


@dataclass(frozen=True, slots=True)
class FreeFallSample:
    """Vertical motion of the sphere's centre in world coordinates (positive Z up)."""

    time_s: float
    height_m: float
    velocity_z_m_s: float


def simulate_free_fall(
    initial_height_m: float,
    initial_velocity_z_m_s: float,
    gravity_z_m_s2: float,
    time_step_s: float,
    steps: int,
    device: str = "cuda:0",
) -> list[FreeFallSample]:
    """Return the initial sample and one sample per semi-implicit Euler step.

    Gravity is signed in world Z. The sphere moves freely without a ground plane.
    A run with zero steps returns its initial state.

    Raises:
        TypeError: If steps is not an integer, or is a boolean.
        ValueError: If steps is negative, the time step is non-positive, or a
            physical input or time step is non-finite.
        SimulationError: If an engine dependency or requested device is missing,
            or the simulator produces a non-finite recorded state.

    Unexpected backend errors propagate with their original traceback.
    """
    # Validate before loading Newton so input errors can be checked on the host.
    FreeFallConfig(
        initial_height_m,
        initial_velocity_z_m_s,
        gravity_z_m_s2,
        time_step_s,
        steps,
        device,
    )

    try:
        import newton
        import warp as wp
    except ModuleNotFoundError as error:
        if error.name not in {"newton", "warp"}:
            raise
        raise SimulationError(
            "Free fall requires Newton and Warp. Install 'brics[newton]' or, "
            "from the checkout, run 'uv sync --locked --extra newton --group dev'."
        ) from error

    available_devices = {str(item) for item in wp.get_devices()}
    if device not in available_devices:
        raise SimulationError(
            f"Requested device {device!r} is unavailable. Available devices: "
            f"{', '.join(sorted(available_devices)) or 'none'}. "
            "Check GPU access and drivers, or explicitly select another device."
        )

    builder = newton.ModelBuilder(
        up_axis=newton.Axis.Z, gravity=(0.0, 0.0, gravity_z_m_s2)
    )
    pose = wp.transform(wp.vec3(0.0, 0.0, initial_height_m), wp.quat_identity())
    body = builder.add_body(xform=pose)
    builder.add_shape_sphere(body, radius=0.1)
    model = builder.finalize(device=device)
    solver = newton.solvers.SolverSemiImplicit(model)
    current = model.state()
    following = model.state()
    control = model.control()

    # Newton stores world-frame linear velocity first, followed by angular velocity.
    current.body_qd.assign([[0.0, 0.0, initial_velocity_z_m_s, 0.0, 0.0, 0.0]])

    def sample(time_s: float) -> FreeFallSample:
        # Copy scalars out of the state before the solver reuses this buffer.
        height_m = float(current.body_q.numpy()[body, 2])
        velocity_z_m_s = float(current.body_qd.numpy()[body, 2])
        # Finite inputs can still overflow the solver's float32 arithmetic.
        # Fail at the first invalid sample so callers cannot use a partial run.
        if not all(map(isfinite, (time_s, height_m, velocity_z_m_s))):
            raise SimulationError(f"Non-finite free-fall state at time {time_s} s")
        return FreeFallSample(time_s, height_m, velocity_z_m_s)

    samples = [sample(0.0)]
    for step in range(1, steps + 1):
        solver.step(current, following, control, None, time_step_s)
        # The completed state becomes the input for the next step.
        current, following = following, current
        samples.append(sample(step * time_step_s))
    return samples
