"""Run a single preloaded rigid block under gravity on CPU."""

from dataclasses import dataclass
from math import cos, dist, isfinite, sin, sqrt
from typing import Any

type Vec3 = tuple[float, float, float]


@dataclass(frozen=True)
class Sample:
    """Copied endpoint in world axes (+Z up), with the preceding line force.

    Position and velocity refer to the centre of mass. Rotation maps body to
    world and omega is angular velocity in world axes. Span is pin to pin.
    Tension is tensile-positive at the previous input time, absent at reset.
    """

    time_s: float
    position_m: Vec3
    rotation_wxyz: tuple[float, float, float, float]
    velocity_m_s: Vec3
    omega_rad_s: Vec3
    span_m: float
    tension_n: float | None


def _sample(
    state: Any,
    body: int,
    time_s: float,
    tension: float | None,
    support: Vec3 = (0.43, 0, 1.75),
) -> Sample:
    x, y, z, i, j, k, w = map(float, state.body_q.numpy()[body])
    vx, vy, vz, wx, wy, wz = map(float, state.body_qd.numpy()[body])
    # Rotate the 0.20 m local Z offset by the endpoint quaternion.
    eye = (
        x + 0.4 * (i * k + w * j),
        y + 0.4 * (j * k - w * i),
        z + 0.2 - 0.4 * (i * i + j * j),
    )
    span = dist(eye, support)
    if not all(map(isfinite, (x, y, z, i, j, k, w, vx, vy, vz, wx, wy, wz, span))):
        raise ValueError(f"Non-finite block state at {time_s} s")
    return Sample(
        time_s, (x, y, z), (w, i, j, k), (vx, vy, vz), (wx, wy, wz), span, tension
    )


def _tension(data: Any, start: Sample, limit: int, line: int) -> float:
    """Read the one permitted row at the input stage of the completed step."""
    span = float(data.ten_length[line])
    if not isfinite(span) or abs(start.span_m - span) > 1e-6:
        raise ValueError(f"Wrong native input span at {start.time_s} s")
    if data.nefc == 0 and span <= 0.75:
        return 0.0
    if data.nefc != 1 or data.efc_type[0] != limit or data.efc_id[0] != line:
        raise ValueError(f"Missing or unexpected line limit at {start.time_s} s")
    force = float(data.efc_force[0])
    if not isfinite(force) or force < 0 or (span < 0.75 - 1e-6 and force != 0):
        raise ValueError(f"Invalid tension {force} N at {start.time_s} s")
    return force


def _expect(label: str, actual: Any, expected: Any) -> None:
    import numpy as np

    if not np.allclose(actual, expected, rtol=0, atol=5e-6):
        raise ValueError(f"Unexpected {label}: {actual}")


def _check_suspension(model: Any, block: int, owner: int, upper: Vec3) -> None:
    """Check the common box and line, with each pin in its owner's frame."""
    import mujoco
    import numpy as np

    if (
        np.any(model.dof_damping)
        or np.any(model.dof_frictionloss)
        or np.any(model.dof_armature)
    ):
        raise ValueError("Unexpected passive joint terms")
    _expect("gravity", model.opt.gravity, (0, 0, -9.81))
    _expect("mass", model.body_mass[block], 12)
    _expect("local centre", model.body_ipos[block], 0)
    # The compiler may reorder principal axes. Transform back to body axes.
    axes = np.empty(9)
    mujoco.mju_quat2Mat(axes, model.body_iquat[block])
    rotation = axes.reshape(3, 3)
    a, b, c = 0.48, 0.72, 0.30
    moments = np.diag([b * b + c * c, a * a + c * c, a * a + b * b]) * (12 / 12)
    _expect(
        "inertia", rotation @ np.diag(model.body_inertia[block]) @ rotation.T, moments
    )

    if (model.ntendon, model.nsite, model.nwrap) != (1, 2, 2) or not (
        model.tendon_limited[0]
        and np.all(model.wrap_type == mujoco.mjtWrap.mjWRAP_SITE)
    ):
        raise ValueError("Expected a two-site line with an upper limit")
    if tuple(model.tendon_range[0]) != (0, 0.75):
        raise ValueError("Expected line range [0, 0.75] m")
    if any(
        (
            model.tendon_stiffness[0],
            model.tendon_damping[0],
            model.tendon_frictionloss[0],
            model.tendon_margin[0],
        )
    ):
        raise ValueError("Unexpected passive line terms or margin")
    _expect("limit gains", model.tendon_solref_lim[0], (0.02, 1))
    _expect("limit impedance", model.tendon_solimp_lim[0], (0.9, 0.95, 0.001, 0.5, 2))
    pins = model.wrap_objid
    _expect("pin owners", model.site_bodyid[pins], (owner, block))
    _expect("local pins", model.site_pos[pins], (upper, (0, 0, 0.2)))


def _check_model(model: Any, initial: Sample, case: str, limit: int, line: int) -> None:
    """Verify the translated MuJoCo model and FK on separate, disposable data."""
    import mujoco

    counts = model.nbody, model.njnt, model.nq, model.nv, model.nu, model.neq
    if (
        counts != (2, 1, 7, 6, 0, 0)
        or model.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE
        or model.jnt_bodyid[0] != 1
    ):
        raise ValueError("Expected one free joint and no other drives or joints")
    _check_suspension(model, 1, 0, (0.43, 0, 1.75))
    pins = model.wrap_objid
    data = mujoco.MjData(model)
    data.qvel[:] = (*initial.velocity_m_s, *initial.omega_rad_s)
    mujoco.mj_forward(model, data)
    _expect("initial pose", data.qpos, (*initial.position_m, *initial.rotation_wxyz))
    _expect(
        "initial velocity", data.qvel, (0, 0, 0.08 if case == "unload" else 0, 0, 0, 0)
    )
    _expect("initial yaw", data.qpos[3:], (sqrt(0.5), 0, 0, sqrt(0.5)))
    # Precomputed from a 0.7504 m span at +0.03 rad or straight down.
    x, y, z = (0.452508623, 0, 0.799937655) if case == "swing" else (0.43, 0, 0.7996)
    _expect("release position", initial.position_m, (x, y, z))
    _expect("world pins", data.site_xpos[pins], ((0.43, 0, 1.75), (x, y, z + 0.20)))
    _expect("initial span", data.ten_length, 0.7504)
    if _tension(data, initial, limit, line) <= 0:
        raise ValueError("Expected a loaded line at release")


def run(case: str, *, refined: bool = False) -> list[Sample]:
    """Rebuild the model and run a fresh CPU episode from time zero.

    Args:
        case: "hang" from rest, "swing" from a 0.03 rad line angle towards
            +X or "unload" with an initial +0.08 m/s vertical speed.
        refined: Halve the step at fixed duration.

    Returns:
        A new list including the initial state and every completed endpoint.

    Raises:
        ValueError: Invalid case or native evidence.
        TypeError: The grid flag is not boolean.
        RuntimeError: A simulation dependency is missing.
    """
    if not isinstance(case, str) or case not in ("hang", "swing", "unload"):
        raise ValueError("Expected hang, swing or unload")
    if not isinstance(refined, bool):
        raise TypeError("Expected a boolean refined flag")
    try:
        import mujoco
        import mujoco_warp  # noqa: F401
        import newton
        import warp  # noqa: F401
    except ModuleNotFoundError as error:
        if error.name not in {"mujoco", "newton", "mujoco_warp", "warp"}:
            raise
        raise RuntimeError("Block suspension needs the locked newton extra") from error
    duration = {"hang": 1.0, "swing": 0.8, "unload": 0.2}[case]
    dt = (0.0005 if case == "unload" else 0.002) / (2 if refined else 1)
    angle = 0.03 if case == "swing" else 0.0
    x = 0.43 + 0.7504 * sin(angle)
    z = 1.75 - 0.7504 * cos(angle) - 0.2
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0, 0, -9.81))
    builder.add_mjcf(f"""
    <mujoco model="block_suspension">
      <option gravity="0 0 -9.81"/>
      <worldbody>
        <site name="support" pos="0.43 0 1.75"/>
        <body name="block" pos="{x} 0 {z}" quat="1 0 0 1">
          <freejoint/>
          <inertial pos="0 0 0" mass="12" diaginertia="0.6084 0.3204 0.7488"/>
          <site name="eye" pos="0 0 0.2"/>
        </body>
      </worldbody>
      <tendon>
        <spatial name="line" limited="true" range="0 0.75" margin="0"
                 stiffness="0" damping="0" frictionloss="0"
                 solreflimit="0.02 1" solimplimit="0.9 0.95 0.001 0.5 2">
          <site site="support"/><site site="eye"/>
        </spatial>
      </tendon>
    </mujoco>
    """)
    body = next(
        i
        for i, name in enumerate(builder.body_label)
        if name.rsplit("/", 1)[-1] == "block"
    )
    model = builder.finalize(device="cpu")
    solver = newton.solvers.SolverMuJoCo(
        model,
        use_mujoco_cpu=True,
        integrator="implicitfast",
        solver="newton",
        iterations=100,
        tolerance=1e-8,
        disable_contacts=True,
        update_data_interval=1,
    )
    current, following = model.state(), model.state()
    control = model.control()
    if case == "unload":
        current.joint_qd.assign([0.0, 0.0, 0.08, 0.0, 0.0, 0.0])
    newton.eval_fk(model, current.joint_q, current.joint_qd, current)
    line = solver.mj_model.tendon("line").id
    limit = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON)
    samples = [_sample(current, body, 0.0, None)]
    _check_model(solver.mj_model, samples[0], case, limit, line)
    for step in range(1, round(duration / dt) + 1):
        current.clear_forces()
        solver.step(current, following, control, None, dt)
        current, following = following, current
        data = solver.mj_data
        if not isfinite(data.time) or abs(data.time - step * dt) > 1e-6:
            raise ValueError(f"Invalid native clock at step {step}")
        force = _tension(data, samples[-1], limit, line)
        if force == 0 and (step == 1 or case != "unload"):
            raise ValueError(f"Invalid tension for {case} at step {step}")
        samples.append(_sample(current, body, step * dt, force))
    return samples
