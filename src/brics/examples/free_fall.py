"""Headless Newton reference experiment for a rigid body in uniform gravity."""

import re
from dataclasses import dataclass
from math import isfinite
from typing import Any

from brics._probe_progress import _progress
from brics._validation import _real_float


class SimulationError(RuntimeError):
    """An expected dependency, device or numerical failure prevented a valid run.

    Args:
        *args: Original exception arguments, including the diagnostic message.
        unsupported_excursion: True only for a physical operating envelope guard.
    """

    def __init__(self, *args: object, unsupported_excursion: bool = False) -> None:
        super().__init__(*args)
        self.unsupported_excursion = unsupported_excursion


_SPHERE_RADIUS_M = 0.1


def backend_description() -> dict[str, Any]:
    """Return this scene's backend realisation for inclusion in run records.

    The scene module owns these facts because it builds the model; recorders
    require them as an input instead of assuming any scene's defaults. Returns
    a new dictionary on each call so callers cannot alter later records.
    """
    return {
        "engine": "newton",
        "solver": "SolverSemiImplicit",
        "sphere_radius_m": _SPHERE_RADIUS_M,
        "world_up_axis": "+Z",
        "ground_contact": False,
        "drag": False,
    }


@dataclass(frozen=True, slots=True)
class FreeFallConfig:
    """Validated free-fall inputs in SI units and world coordinates (positive Z up).

    Validation does not import the engine or establish device availability.
    Real physical inputs are stored as plain floats for the engine and records;
    booleans are rejected.

    Attributes:
        initial_height_m: Initial world-Z position of the sphere's centre in
            metres. Must be finite; negative heights are allowed.
        initial_velocity_z_m_s: Finite initial vertical velocity in metres per
            second. Positive values launch the sphere upwards.
        gravity_z_m_s2: Finite, signed vertical acceleration in metres per second
            squared. Negative values accelerate the sphere downwards.
        time_step_s: Finite, strictly positive duration of each physics step
            in seconds.
        steps: Non-negative integer number of physics steps; booleans are
            rejected. Zero requests only the initial sample.
        device: Explicit ``cpu`` or ``cuda:N`` device name. The simulator must
            find this device at runtime; it never silently selects another.

    Raises:
        TypeError: If steps is not an integer or is a boolean, or a physical
            input cannot be interpreted as a real number.
        ValueError: If a numeric input violates the constraints above or the
            device name has an unsupported format.
    """

    initial_height_m: float = 1.0
    initial_velocity_z_m_s: float = 0.0
    gravity_z_m_s2: float = -9.81
    time_step_s: float = 0.01
    steps: int = 40
    device: str = "cuda:0"

    def __post_init__(self) -> None:
        for name in (
            "initial_height_m",
            "initial_velocity_z_m_s",
            "gravity_z_m_s2",
            "time_step_s",
        ):
            object.__setattr__(self, name, _real_float(getattr(self, name), name))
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
    """Immutable vertical state of the sphere's centre (world positive Z up).

    Attributes:
        time_s: Elapsed simulation time in seconds; zero for the initial sample.
        height_m: World-Z position of the sphere's centre in metres, which may
            be negative because the example has no ground plane.
        velocity_z_m_s: Signed vertical velocity in metres per second;
            positive values indicate upward motion.
    """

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
    Each call creates a fresh model. Unexpected backend errors propagate with
    their original traceback.

    Args:
        initial_height_m: Finite initial world-Z position of the sphere's centre
            in metres. Negative heights are allowed.
        initial_velocity_z_m_s: Finite initial vertical velocity in metres per
            second, positive upwards.
        gravity_z_m_s2: Finite constant vertical acceleration in metres per
            second squared, normally negative for downward gravity.
        time_step_s: Finite, strictly positive duration of each step in seconds.
        steps: Non-negative integer step count, excluding booleans. Zero returns
            only the initial state.
        device: Explicit ``cpu`` or ``cuda:N`` device to execute on. A missing
            device is an error; there is no automatic fallback.

    Returns:
        A new list of steps + 1 immutable samples, starting at time zero and
        followed by the state after each completed step. Scalar values are
        copied out of the engine; callers may modify the list independently.

    Raises:
        TypeError: If steps is not an integer or is a boolean, or a physical
            input cannot be interpreted as a real number.
        ValueError: If steps is negative, the time step is non-positive, or a
            physical input or time step is non-finite; also for an unsupported
            device-name format.
        SimulationError: If an engine dependency or requested device is missing,
            or the simulator produces a non-finite recorded state.
    """
    # Validate before loading Newton so input errors can be checked on the host.
    config = FreeFallConfig(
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
        up_axis=newton.Axis.Z, gravity=(0.0, 0.0, config.gravity_z_m_s2)
    )
    pose = wp.transform(
        wp.vec3(0.0, 0.0, config.initial_height_m), wp.quat_identity(dtype=wp.float32)
    )
    body = builder.add_body(xform=pose)
    builder.add_shape_sphere(body, radius=_SPHERE_RADIUS_M)
    model = builder.finalize(device=device)
    solver = newton.solvers.SolverSemiImplicit(model)
    current = model.state()
    following = model.state()
    control = model.control()

    # Newton stores world-frame linear velocity first, followed by angular velocity.
    current.body_qd.assign([[0.0, 0.0, config.initial_velocity_z_m_s, 0.0, 0.0, 0.0]])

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
    try:
        for step in range(1, steps + 1):
            solver.step(current, following, control, None, config.time_step_s)
            # The completed state becomes the input for the next step.
            current, following = following, current
            samples.append(sample(step * config.time_step_s))
    except Exception:
        # The list never escapes a failed call. Only appended, finite samples
        # count, on this simulation's own clock even after reconstruction.
        progress = _progress()
        if progress.simulation_role is not None:
            progress.observed(progress.simulation_role, 0, len(samples) - 1)
        raise
    return samples
