"""Exploratory COM-attached unilateral spring, integrated only by Newton.

This is experiment code, not a supported BRICS scene. The line has a fixed
rest length, finite stiffness and a clipped radial damper. Its force law is a
declared numerical model, not a calibrated rope or impact model.
"""

from functools import cache
from math import isfinite, pi, sqrt
from typing import Any


def unilateral_tension_n(
    length_m: float,
    radial_speed_m_s: float,
    rest_length_m: float,
    stiffness_n_m: float,
    damping_n_s_m: float,
) -> float:
    """Return tensile force; slack and net compressive forces are exactly zero.

    Args:
        length_m: Non-negative anchor-to-COM separation in metres.
        radial_speed_m_s: Relative radial speed, positive when separating.
        rest_length_m: Unstretched line length in metres.
        stiffness_n_m: Positive axial stiffness in newtons per metre.
        damping_n_s_m: Non-negative axial damping in newton seconds per metre.

    This function is also compiled as a Warp device function at runtime, keeping
    the tested scalar law and the force applied by the engine identical.
    """
    if length_m <= rest_length_m:
        return 0.0
    return max(
        0.0,
        stiffness_n_m * (length_m - rest_length_m) + damping_n_s_m * radial_speed_m_s,
    )


@cache
def _force_kernel() -> Any:
    import warp as wp

    tension_function = wp.func(unilateral_tension_n)

    @wp.kernel
    def apply_line_force(
        body_q: wp.array(dtype=wp.transform),
        body_qd: wp.array(dtype=wp.spatial_vector),
        body_f: wp.array(dtype=wp.spatial_vector),
        force_n: wp.array(dtype=float),
        anchor_z_m: float,
        anchor_velocity_z_m_s: float,
        stiffness_n_m: float,
        damping_n_s_m: float,
    ):
        displacement = wp.transform_get_translation(body_q[0]) - wp.vec3(
            0.0, 0.0, anchor_z_m
        )
        length_m = wp.length(displacement)
        tension_n = float(0.0)  # noqa: UP018 - mutable Warp scalar, not a constant
        force_world_n = wp.vec3(0.0)
        if length_m > 1.0:
            direction = displacement / length_m
            velocity = wp.spatial_top(body_qd[0]) - wp.vec3(
                0.0, 0.0, anchor_velocity_z_m_s
            )
            radial_speed_m_s = wp.dot(velocity, direction)
            tension_n = tension_function(
                length_m, radial_speed_m_s, 1.0, stiffness_n_m, damping_n_s_m
            )
            force_world_n = -tension_n * direction
        body_f[0] = wp.spatial_vector(force_world_n, wp.vec3(0.0))
        force_n[0] = tension_n

    return apply_line_force


class UnilateralSpring:
    """One 1 kg rigid body attached at its COM to a 1 m spring at world origin.

    Uses positive world Z up, SI units and Newton's native xyzw quaternion
    ordering in experiment observations. No geometry or contacts are present;
    the body's inertia is that of a 0.1 m radius solid sphere. Rotation is free
    and dynamically irrelevant because gravity and spring act at its COM.

    Args:
        device: Explicit available ``cpu`` or ``cuda:N`` device.
        position_world_m: Initial COM position as world x, y, z metres.
        velocity_world_m_s: Initial COM velocity as world x, y, z metres/second.
        gravity_z_m_s2: Signed acceleration in world Z, normally negative.
        anchor_velocity_z_m_s: Prescribed constant anchor velocity in world Z.
        stiffness_n_m: Strictly positive axial stiffness in newtons/metre.
        damping_n_s_m: Non-negative axial damping in newton seconds/metre.
        limit_time_constant_s: Unused shared experiment setting; this candidate
            has no tendon-limit solver or time constant.
    """

    def __init__(
        self,
        *,
        device: str,
        position_world_m: tuple[float, float, float],
        velocity_world_m_s: tuple[float, float, float],
        gravity_z_m_s2: float = -9.81,
        anchor_velocity_z_m_s: float = 0.0,
        stiffness_n_m: float = 20000.0,
        damping_n_s_m: float = 100.0,
        limit_time_constant_s: float = 0.02,
    ) -> None:
        import newton
        import warp as wp

        self.wp = wp
        if device not in {str(item) for item in wp.get_devices()}:
            raise ValueError(f"Requested device {device!r} is unavailable")
        self.device = device
        self.gravity_z_m_s2 = gravity_z_m_s2
        self.anchor_velocity_z_m_s = anchor_velocity_z_m_s
        self.stiffness_n_m = stiffness_n_m
        self.damping_n_s_m = damping_n_s_m
        self.time_s = 0.0
        self._has_stepped = False
        builder = newton.ModelBuilder(
            up_axis=newton.Axis.Z, gravity=(0.0, 0.0, gravity_z_m_s2)
        )
        builder.add_body(
            xform=wp.transform(wp.vec3(*position_world_m), wp.quat_identity()),
            mass=1.0,
            inertia=wp.mat33(0.004, 0.0, 0.0, 0.0, 0.004, 0.0, 0.0, 0.0, 0.004),
            label="payload",
        )
        self.model = builder.finalize(device=device)
        self.solver = newton.solvers.SolverSemiImplicit(self.model, angular_damping=0.0)
        self.current = self.model.state()
        self.following = self.model.state()
        self.control = self.model.control()
        self.current.body_qd.assign([[*velocity_world_m_s, 0.0, 0.0, 0.0]])
        self._force_n = wp.zeros(1, dtype=float, device=device)
        self._apply_force = _force_kernel()

    def step(self, dt: float) -> None:
        """Apply the input-state line force and advance Newton by dt seconds."""
        if not isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        self.current.clear_forces()
        self.wp.launch(
            self._apply_force,
            dim=1,
            inputs=[
                self.current.body_q,
                self.current.body_qd,
                self.current.body_f,
                self._force_n,
                self.anchor_velocity_z_m_s * self.time_s,
                self.anchor_velocity_z_m_s,
                self.stiffness_n_m,
                self.damping_n_s_m,
            ],
            device=self.device,
        )
        self.solver.step(self.current, self.following, self.control, None, dt)
        self.current, self.following = self.following, self.current
        self.time_s += dt
        self._has_stepped = True

    def observe(self) -> dict[str, Any]:
        """Copy endpoint state and last input-state tensile force to plain data.

        The force is unavailable (None) before any step. After stepping it
        describes the beginning of the most recently integrated interval;
        position, velocity and anchor position describe its end.
        """
        pose = self.current.body_q.numpy()[0]
        velocity = self.current.body_qd.numpy()[0]
        return {
            "position_world_m": pose[:3].tolist(),
            "velocity_world_m_s": velocity[:3].tolist(),
            "rotation_xyzw": pose[3:].tolist(),
            "angular_velocity_world_rad_s": velocity[3:].tolist(),
            "anchor_position_world_m": [
                0.0,
                0.0,
                self.anchor_velocity_z_m_s * self.time_s,
            ],
            "anchor_time_s": self.time_s,
            "line_force_n": (
                float(self._force_n.numpy()[0]) if self._has_stepped else None
            ),
        }

    def metadata(self) -> dict[str, Any]:
        """Return the exact model settings and force-observation semantics."""
        return {
            "engine": "newton",
            "solver": "SolverSemiImplicit",
            "device": self.device,
            "mass_kg": float(self.model.body_mass.numpy()[0]),
            "rest_length_m": 1.0,
            "period_reference_s": 2.0 * pi / sqrt(9.81),
            "attachment": "payload centre of mass",
            "gravity_z_m_s2": self.gravity_z_m_s2,
            "stiffness_n_m": self.stiffness_n_m,
            "damping_n_s_m": self.damping_n_s_m,
            "angular_damping": 0.0,
            "anchor_velocity_z_m_s": self.anchor_velocity_z_m_s,
            "contacts": False,
            "line_force_semantics": (
                "actual applied tensile force at input state of last step; "
                "None before first step; max(0, k*(r-L)+c*radial_speed) for "
                "r>L, exactly zero otherwise"
            ),
            "pose_convention": "COM local-to-world; quaternion xyzw",
            "world_up": "+Z",
            "checkpoint_status": "not implemented in this spike",
        }
