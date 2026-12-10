"""Throwaway, explicitly configured suspension constructions for PR 0.

Positions, COM velocities and applied forces use world coordinates with +Z up.
Newton quaternions are local-to-world and ordered x, y, z, w. These constructors
are experiment implementation details, not supported BRICS scene APIs.
"""

from math import atan2, isclose, pi, sqrt
from typing import Any


def _runtime(device: str) -> tuple[Any, Any]:
    import newton
    import warp as wp

    if device not in {str(item) for item in wp.get_devices()}:
        raise RuntimeError(f"Requested device {device!r} is unavailable")
    return newton, wp


def _observation(scene: Any, line_force_n: float | None) -> dict[str, Any]:
    pose = scene.current.body_q.numpy()[scene.payload]
    velocity = scene.current.body_qd.numpy()[scene.payload]
    anchor = (
        scene.current.body_q.numpy()[scene.anchor, :3].astype(float).tolist()
        if hasattr(scene, "anchor")
        else [0.0, 0.0, 0.0]
    )
    return {
        "position_world_m": pose[:3].astype(float).tolist(),
        "velocity_world_m_s": velocity[:3].astype(float).tolist(),
        "rotation_xyzw": pose[3:].astype(float).tolist(),
        "angular_velocity_world_rad_s": velocity[3:].astype(float).tolist(),
        "anchor_position_world_m": anchor,
        "anchor_time_s": (
            scene.time_s - scene.last_dt
            if scene.anchor_velocity_z_m_s and scene.steps
            else scene.time_s
        ),
        "line_force_n": line_force_n,
    }


class MujocoTendon:
    """Two-site, upper-limit-only spatial tendon through Newton's MuJoCo solver."""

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
        newton, wp = _runtime(device)
        self.device = device
        self.gravity_z_m_s2 = gravity_z_m_s2
        self.anchor_velocity_z_m_s = anchor_velocity_z_m_s
        self.limit_time_constant_s = limit_time_constant_s
        self.time_s = 0.0
        self.steps = 0
        self.last_dt = 0.0
        self.wp = wp
        self.deterministic_mode = str(wp.config.deterministic)
        self.ignored_spring_parameters = (stiffness_n_m, damping_n_s_m)
        builder = newton.ModelBuilder(
            up_axis=newton.Axis.Z, gravity=(0.0, 0.0, gravity_z_m_s2)
        )
        position_text = " ".join(str(value) for value in position_world_m)
        builder.add_mjcf(f"""
        <mujoco model="pr0_spatial_tendon">
          <option gravity="0 0 {gravity_z_m_s2}"/>
          <worldbody>
            <body name="anchor" pos="0 0 0">
              <site name="anchor_site" pos="0 0 0"/>
            </body>
            <body name="payload" pos="{position_text}">
              <freejoint name="payload_free"/>
              <inertial pos="0 0 0" mass="1" diaginertia="0.004 0.004 0.004"/>
              <site name="payload_site" pos="0 0 0"/>
            </body>
          </worldbody>
          <tendon>
            <spatial name="line" limited="true" range="0 1"
                     stiffness="0" damping="0" frictionloss="0" margin="0"
                     solreflimit="{limit_time_constant_s} 1"
                     solimplimit="0.9 0.95 0.001 0.5 2">
              <site site="anchor_site"/>
              <site site="payload_site"/>
            </spatial>
          </tendon>
        </mujoco>
        """)
        self.anchor = next(
            index
            for index, label in enumerate(builder.body_label)
            if label.rsplit("/", 1)[-1] == "anchor"
        )
        self.payload = next(
            index
            for index, label in enumerate(builder.body_label)
            if label.rsplit("/", 1)[-1] == "payload"
        )
        self.model = builder.finalize(device=device)
        self.anchor_joint = builder.joint_child.index(self.anchor)
        self.solver = newton.solvers.SolverMuJoCo(
            self.model,
            use_mujoco_cpu=device == "cpu",
            integrator="implicitfast",
            solver="newton",
            iterations=100,
            tolerance=1.0e-8,
            disable_contacts=True,
            update_data_interval=1,
        )
        if self.solver.mj_model.ntendon != 1 or self.solver.mj_model.nv != 6:
            raise RuntimeError("Expected one spatial tendon and one free payload")
        self.current = self.model.state()
        self.following = self.model.state()
        self.control = self.model.control()
        self.current.joint_qd.assign([*velocity_world_m_s, 0.0, 0.0, 0.0])
        newton.eval_fk(
            self.model, self.current.joint_q, self.current.joint_qd, self.current
        )

    def step(self, dt: float) -> None:
        """Advance one interval, with a prescribed anchor at the interval start."""
        if self.anchor_velocity_z_m_s:
            anchor_z = self.anchor_velocity_z_m_s * self.time_s
            # Fixed-root MuJoCo bodies are mocap bodies, not dynamically
            # integrated bodies. Changing State.body_q alone is discarded.
            # Author the native mocap input and matching Newton FK transform.
            transforms = self.model.joint_X_p.numpy()
            transforms[self.anchor_joint, 2] = anchor_z
            self.model.joint_X_p.assign(transforms)
            if self.device == "cpu":
                self.solver.mj_data.mocap_pos[0] = [0.0, 0.0, anchor_z]
            else:
                self.solver.mjw_data.mocap_pos.assign([[[0.0, 0.0, anchor_z]]])
            poses = self.current.body_q.numpy()
            poses[self.anchor, 2] = anchor_z
            self.current.body_q.assign(poses)
        self.current.clear_forces()
        self.solver.step(self.current, self.following, self.control, None, dt)
        self.current, self.following = self.following, self.current
        self.time_s += dt
        self.steps += 1
        self.last_dt = dt

    def observe(self) -> dict[str, Any]:
        """Copy endpoint state and the previous interval's native limit force."""
        tension = None
        if self.steps:
            # Only the free payload has DOFs and only the tendon creates a
            # constraint. Its first three generalised forces are world force.
            if self.device == "cpu":
                force = self.solver.mj_data.qfrc_constraint[:3]
            else:
                force = self.solver.mjw_data.qfrc_constraint.numpy()[0, :3]
            previous = self.following.body_q.numpy()
            radial = previous[self.payload, :3] - previous[self.anchor, :3]
            radius = sqrt(float(radial @ radial))
            tension = -float(force @ radial) / radius if radius else None
        return _observation(self, tension)

    def metadata(self) -> dict[str, Any]:
        """Return selected settings and the limits of this construction."""
        return {
            "candidate": "mujoco_tendon",
            "period_reference_s": 2.0 * pi / sqrt(abs(self.gravity_z_m_s2)),
            "solver": "SolverMuJoCo",
            "execution": "MuJoCo C" if self.device == "cpu" else "MuJoCo Warp",
            "device": self.device,
            "gravity_z_m_s2": self.gravity_z_m_s2,
            "anchor_velocity_z_m_s": self.anchor_velocity_z_m_s,
            "deterministic_mode": self.deterministic_mode,
            "mass_kg": 1.0,
            "nominal_length_m": 1.0,
            "attachment": "payload COM, two-site spatial upper-limit tendon",
            "integrator": "implicitfast",
            "iterations": 100,
            "tolerance": 1.0e-8,
            "update_data_interval": 1,
            "solreflimit": [self.limit_time_constant_s, 1.0],
            "solimplimit": [0.9, 0.95, 0.001, 0.5, 2.0],
            "tendon_stiffness_n_m": 0.0,
            "tendon_damping_n_s_m": 0.0,
            "ignored_common_spring_parameters": list(self.ignored_spring_parameters),
            "ground_contact": False,
            "line_force_semantics": (
                "Signed tensile-positive native qfrc_constraint projected along "
                "the input-state radial direction; sole constraint is the tendon. "
                "Describes the preceding integration interval, not endpoint force."
            ),
            "anchor_motion": (
                "prescribed native mocap pose and Newton fixed-joint transform "
                "at interval start; anchor_time_s records the input time; "
                "the solver does not receive a kinematic anchor velocity"
            ),
            "checkpoint": "Newton State alone excludes MuJoCo solver internals",
        }


class JointPendulum:
    """Bilateral planar physical pendulum, with an explicitly finite bob inertia."""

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
        x, y, z = position_world_m
        vx, vy, vz = velocity_world_m_s
        if not isclose(x * x + y * y + z * z, 1.0, abs_tol=1e-6):
            raise NotImplementedError(
                "Joint pendulum requires a fixed-length 1 m initial state"
            )
        if abs(y) > 1e-7 or abs(vy) > 1e-7 or abs(x * vx + z * vz) > 1e-6:
            raise NotImplementedError(
                "Joint pendulum requires planar tangential initial velocity"
            )
        if anchor_velocity_z_m_s:
            raise NotImplementedError("Moving anchor is outside this joint comparator")
        newton, wp = _runtime(device)
        self.device = device
        self.gravity_z_m_s2 = gravity_z_m_s2
        self.anchor_velocity_z_m_s = anchor_velocity_z_m_s
        self.time_s = 0.0
        self.steps = 0
        self.deterministic_mode = str(wp.config.deterministic)
        self.ignored_spring_parameters = (
            stiffness_n_m,
            damping_n_s_m,
            limit_time_constant_s,
        )
        angle = atan2(-x, -z)
        builder = newton.ModelBuilder(
            up_axis=newton.Axis.Z, gravity=(0.0, 0.0, gravity_z_m_s2)
        )
        builder.request_state_attributes("body_parent_f")
        self.payload = builder.add_link(
            xform=wp.transform(
                position_world_m, wp.quat_from_axis_angle(wp.vec3(0, 1, 0), angle)
            ),
            mass=1.0,
            inertia=wp.mat33(0.004, 0.0, 0.0, 0.0, 0.004, 0.0, 0.0, 0.0, 0.004),
            label="payload",
        )
        joint = builder.add_joint_revolute(
            parent=-1,
            child=self.payload,
            parent_xform=wp.transform_identity(),
            child_xform=wp.transform((0.0, 0.0, 1.0), wp.quat_identity()),
            axis=newton.Axis.Y,
            damping=0.0,
            armature=0.0,
            target_ke=0.0,
            target_kd=0.0,
            limit_lower=-1e6,
            limit_upper=1e6,
            label="pivot",
        )
        builder.add_articulation([joint])
        builder.joint_q[0] = angle
        builder.joint_qd[0] = z * vx - x * vz
        self.model = builder.finalize(device=device)
        self.solver = newton.solvers.SolverFeatherstone(
            self.model, angular_damping=0.0, update_mass_matrix_interval=1
        )
        self.current = self.model.state()
        self.following = self.model.state()
        self.control = self.model.control()
        newton.eval_fk(
            self.model, self.current.joint_q, self.current.joint_qd, self.current
        )

    def step(self, dt: float) -> None:
        """Advance one interval with the bilateral joint active."""
        self.current.clear_forces()
        self.solver.step(self.current, self.following, self.control, None, dt)
        self.current, self.following = self.following, self.current
        self.time_s += dt
        self.steps += 1

    def observe(self) -> dict[str, Any]:
        """Copy endpoint state and signed radial RNEA force diagnostic."""
        tension = None
        if self.steps:
            previous_position = self.following.body_q.numpy()[self.payload, :3]
            force = self.current.body_parent_f.numpy()[self.payload, :3]
            radius = sqrt(float(previous_position @ previous_position))
            tension = -float(force @ previous_position) / radius
        return _observation(self, tension)

    def metadata(self) -> dict[str, Any]:
        """Return the rigid-link approximation and its independent reference."""
        return {
            "candidate": "joint_pendulum",
            "period_reference_s": 2.0 * pi * sqrt(1.004 / abs(self.gravity_z_m_s2)),
            "solver": "SolverFeatherstone",
            "device": self.device,
            "gravity_z_m_s2": self.gravity_z_m_s2,
            "anchor_velocity_z_m_s": self.anchor_velocity_z_m_s,
            "deterministic_mode": self.deterministic_mode,
            "mass_kg": 1.0,
            "nominal_length_m": 1.0,
            "bob_inertia_kg_m2": 0.004,
            "period_reference": "2*pi*sqrt((m*L**2+I)/(m*g*L))",
            "period_ratio_to_point_pendulum": sqrt(1.004),
            "angular_damping": 0.0,
            "joint_damping": 0.0,
            "joint_armature": 0.0,
            "update_mass_matrix_interval": 1,
            "ground_contact": False,
            "tension_only": False,
            "slack": "unsupported: initial states with radius != 1 m are rejected",
            "anchor_motion": "unsupported",
            "ignored_common_spring_parameters": list(self.ignored_spring_parameters),
            "line_force_semantics": (
                "Signed tensile-positive radial projection of body_parent_f "
                "from Featherstone RNEA at interval input state. Equilibrium "
                "reaction; dynamic force remains a diagnostic, not calibrated tension."
            ),
        }
