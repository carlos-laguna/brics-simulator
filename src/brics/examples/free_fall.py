"""Headless Newton reference experiment for a rigid body in uniform gravity."""

from dataclasses import dataclass
from math import isfinite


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
    """
    if isinstance(steps, bool) or not isinstance(steps, int):
        raise TypeError("steps must be an integer")
    if steps < 0:
        raise ValueError("steps must be non-negative")
    if not isfinite(time_step_s) or time_step_s <= 0:
        raise ValueError("time_step_s must be finite and positive")
    if not all(
        map(isfinite, (initial_height_m, initial_velocity_z_m_s, gravity_z_m_s2))
    ):
        raise ValueError("initial height, initial velocity and gravity must be finite")

    # The Isaac Lab environment supplies the engine when a simulation is requested.
    import newton
    import warp as wp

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
        return FreeFallSample(
            time_s=time_s,
            height_m=float(current.body_q.numpy()[body, 2]),
            velocity_z_m_s=float(current.body_qd.numpy()[body, 2]),
        )

    samples = [sample(0.0)]
    for step in range(1, steps + 1):
        solver.step(current, following, control, None, time_step_s)
        # The completed state becomes the input for the next step.
        current, following = following, current
        samples.append(sample(step * time_step_s))
    return samples
