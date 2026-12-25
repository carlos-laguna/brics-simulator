"""Move the upper pin with two bounded drives on one finite-mass support."""

from collections.abc import Callable
from dataclasses import dataclass
from itertools import pairwise
from math import asin, dist, isfinite, sqrt
from typing import Any

from .motion import Sample, Vec3, _check_suspension, _expect, _sample, _tension

type Pair = tuple[float, float]

_MODEL = """
<mujoco model="support_travel">
  <option gravity="0 0 -9.81"/>
  <worldbody>
    <body name="support" pos="0.43 0 1.75">
      <joint name="x" type="slide" axis="1 0 0" limited="true" range="-0.06 0.06"/>
      <joint name="z" type="slide" axis="0 0 1" limited="true" range="-0.55 0.05"/>
      <inertial pos="0 0 0" mass="12" diaginertia=".08 .08 .08"/>
      <site name="pin"/>
    </body>
    <body name="block" pos="0.43 0 0.7996" quat="1 0 0 1">
      <freejoint/>
      <inertial pos="0 0 0" mass="12" diaginertia=".6084 .3204 .7488"/>
      <site name="eye" pos="0 0 0.2"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="line" limited="true" range="0 0.75" margin="0"
             stiffness="0" damping="0" frictionloss="0"
             solreflimit="0.02 1" solimplimit="0.9 0.95 0.001 0.5 2">
      <site site="pin"/><site site="eye"/>
    </spatial>
  </tendon>
  <actuator>
    <general joint="x" gear="1" gaintype="fixed" gainprm="3600"
             biastype="affine" biasprm="0 0 -3600"
             ctrllimited="true" ctrlrange="-.08 .08"
             forcelimited="true" forcerange="-40 40"/>
    <general joint="z" gear="1" gaintype="fixed" gainprm="3600"
             biastype="affine" biasprm="235.44 0 -3600"
             ctrllimited="true" ctrlrange="-.35 .35"
             forcelimited="true" forcerange="-300 300"/>
  </actuator>
</mujoco>
"""


@dataclass(frozen=True)
class Frame:
    """Copied endpoint at block.time_s and preceding native drive readings.

    Support position and COM velocity use world XYZ. Input and effort use
    X then Z, positive right and up, and are absent at reset.
    """

    block: Sample
    support_m: Vec3
    velocity_m_s: Vec3
    input_m_s: Pair | None
    effort_n: Pair | None


def _check_drive(solver: Any, first: Frame, limit: int) -> None:
    """Inspect compiled transmissions and independent forward kinematics."""
    import mujoco

    m = solver.mj_model
    if (m.nbody, m.njnt, m.nq, m.nv, m.nu, m.na, m.neq) != (3, 3, 9, 8, 2, 0, 0):
        raise ValueError("Expected two slides and a free block")
    flags = mujoco.mjtDisableBit
    if m.opt.disableflags & (int(flags.mjDSBL_ACTUATION) | int(flags.mjDSBL_CLAMPCTRL)):
        raise ValueError("Drive or control limits disabled")
    _expect("integrator", m.opt.integrator, int(mujoco.mjtIntegrator.mjINT_EULER))
    _expect("slide margin", m.jnt_margin[:2], 0)
    slide = int(mujoco.mjtJoint.mjJNT_SLIDE)
    _expect("joints", m.jnt_type, (slide, slide, int(mujoco.mjtJoint.mjJNT_FREE)))
    _expect("joint owners", m.jnt_bodyid, (1, 1, 2))
    _expect("parents", m.body_parentid[1:], (0, 0))
    _expect("axes", m.jnt_axis[:2], ((1, 0, 0), (0, 0, 1)))
    _expect("joint limits", m.jnt_limited, (1, 1, 0))
    _expect("travel", m.jnt_range[:2], ((-0.06, 0.06), (-0.55, 0.05)))
    _expect("support mass", m.body_mass[1], 12)
    _expect("support inertia", m.body_inertia[1], 0.08)
    _expect("support centre", m.body_ipos[1], 0)
    _expect("gravity compensation", m.body_gravcomp, 0)
    _expect("joint spring", m.jnt_stiffness, 0)
    _expect("direct control", solver.mjc_actuator_ctrl_source.numpy(), 1)
    _expect("control order", solver.mjc_actuator_to_newton_idx.numpy(), (0, 1))
    _expect("transmission", m.actuator_trnid[:, 0], (0, 1))
    _expect("joint drive", m.actuator_trntype, int(mujoco.mjtTrn.mjTRN_JOINT))
    _expect("gear", m.actuator_gear, (1, 0, 0, 0, 0, 0))
    _expect("gain type", m.actuator_gaintype, int(mujoco.mjtGain.mjGAIN_FIXED))
    _expect("bias type", m.actuator_biastype, int(mujoco.mjtBias.mjBIAS_AFFINE))
    _expect("gain", m.actuator_gainprm[:, 0], 3600)
    _expect("bias", m.actuator_biasprm[:, :3], ((0, 0, -3600), (235.44, 0, -3600)))
    _expect("speed limits", m.actuator_ctrllimited, 1)
    _expect("speed", m.actuator_ctrlrange, ((-0.08, 0.08), (-0.35, 0.35)))
    _expect("effort limits", m.actuator_forcelimited, 1)
    _expect("effort", m.actuator_forcerange, ((-40, 40), (-300, 300)))
    _check_suspension(m, 2, 1, (0, 0, 0))
    data = mujoco.MjData(m)
    mujoco.mj_forward(m, data)
    _expect("support orientation", data.xquat[1], (1, 0, 0, 0))
    _expect(
        "initial pose",
        data.qpos,
        (0, 0, *first.block.position_m, *first.block.rotation_wxyz),
    )
    _expect("initial yaw", first.block.rotation_wxyz, (sqrt(0.5), 0, 0, sqrt(0.5)))
    _expect(
        "initial velocities",
        first.velocity_m_s + first.block.velocity_m_s + first.block.omega_rad_s,
        0,
    )
    _expect("support", first.support_m, (0.43, 0, 1.75))
    _expect(
        "world pins", data.site_xpos[m.wrap_objid], ((0.43, 0, 1.75), (0.43, 0, 0.9996))
    )
    if _tension(data, first.block, limit, 0) <= 0:
        raise ValueError("Expected initial loading")


def _rise(tick: int, start: int, ticks: int = 500) -> float:
    """Quintic stroke fraction with zero endpoint speed and acceleration."""
    u = min(1.0, max(0.0, (tick - start) / ticks))
    return u**3 * (10 + u * (-15 + 6 * u))


def _target(tick: int) -> Pair:
    """Reference displacement at a 2 ms boundary, independent of solver step."""
    # Split each stroke by half a pitch period and return one swing period later.
    x = 0.015 * (
        _rise(tick, 250) + _rise(tick, 467) - _rise(tick, 1261) - _rise(tick, 1478)
    )
    return x, -0.5 * _rise(tick, 2250, 1500)


def _commands(case: str) -> list[Pair]:
    if case == "hold":
        return [(0.0, 0.0)] * 4250
    targets = [_target(i) for i in range(4251)]
    return [
        ((x1 - x0) / 0.002, (z1 - z0) / 0.002)
        for (x0, z0), (x1, z1) in pairwise(targets)
    ]


def run(case: str, *, refined: bool = False) -> list[Frame]:
    """Rebuild the CPU model and drive both slides under gravity.

    Args:
        case: "hold" at zero velocity or "travel" out, back and down.
        refined: Use a 1 ms step in place of 2 ms.

    Returns:
        Fresh frames including reset and each endpoint through 8.5 s.

    Raises:
        ValueError: Unknown case or invalid native evidence.
        TypeError: Non-boolean grid flag.
        RuntimeError: Missing simulation dependency.
    """
    if not isinstance(case, str) or case not in ("hold", "travel"):
        raise ValueError("Expected hold or travel")
    if not isinstance(refined, bool):
        raise TypeError("Expected a boolean refined flag")
    return _simulate(_commands(case), refined)


def _build(xml: str, *, tolerance: float = 1e-8, **options: Any) -> tuple[Any, Any]:
    """Compile the driven support in a single Newton CPU solver."""
    try:
        import mujoco  # noqa: F401
        import mujoco_warp  # noqa: F401
        import newton
        import warp  # noqa: F401
    except ModuleNotFoundError as error:
        if error.name not in {"mujoco", "newton", "mujoco_warp", "warp"}:
            raise
        raise RuntimeError("Support travel needs the locked newton extra") from error

    builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0, 0, -9.81))
    builder.add_mjcf(xml)
    model = builder.finalize(device="cpu")
    solver = newton.solvers.SolverMuJoCo(
        model,
        use_mujoco_cpu=True,
        integrator="euler",
        solver="newton",
        iterations=100,
        tolerance=tolerance,
        **options,
        update_data_interval=1,
    )
    return model, solver


def _simulate(commands: list[Pair], refined: bool) -> list[Frame]:
    """Play one 2 ms input stream from reset, including native-input replay."""
    model, solver = _build(_MODEL, disable_contacts=True)
    return _play(model, solver, commands, refined, _tension)


def _play(
    model: Any,
    solver: Any,
    commands: list[Pair],
    refined: bool,
    read_force: Callable[[Any, Sample, int, int], float],
) -> list[Frame]:
    """Step the drives, letting the scene account for all constraint rows."""
    import mujoco
    import newton

    if len(commands) != 4250:
        raise ValueError("Expected 8.5 s of drive inputs")
    current, following = model.state(), model.state()
    control = model.control()
    newton.eval_fk(model, current.joint_q, current.joint_qd, current)
    limit = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON)

    def frame(
        t: float, tension: float | None, command: Pair | None, effort: Pair | None
    ) -> Frame:
        x, y, z = map(float, current.body_q.numpy()[0, :3])
        u, v, w = map(float, current.body_qd.numpy()[0, :3])
        block = _sample(current, 1, t, tension, (x, y, z))
        return Frame(block, (x, y, z), (u, v, w), command, effort)

    trace = [frame(0, None, None, None)]
    _check_drive(solver, trace[0], limit)
    dt = 0.001 if refined else 0.002
    repeat = 2 if refined else 1
    for step in range(1, len(commands) * repeat + 1):
        request = commands[(step - 1) // repeat]
        if not (abs(request[0]) <= 0.08 and abs(request[1]) <= 0.35):
            raise ValueError(f"Invalid velocity request at step {step}")
        control.mujoco.ctrl.assign(list(request))
        current.clear_forces()
        solver.step(current, following, control, None, dt)
        current, following = following, current
        data = solver.mj_data
        if not isfinite(data.time) or abs(data.time - step * dt) > 1e-6:
            raise ValueError(f"Invalid native clock at step {step}")
        force = read_force(data, trace[-1].block, limit, 0)
        ux, uz = map(float, data.ctrl)
        fx, fz = map(float, data.actuator_force)
        if not 0 < force < 200 or not all(map(isfinite, (ux, uz, fx, fz))):
            raise ValueError(f"Invalid native force or input at step {step}")
        if dist(request, (ux, uz)) > 2e-8:
            raise ValueError(f"Unexpected native input at step {step}")
        vx, _, vz = trace[-1].velocity_m_s
        expected = (3600 * (ux - vx), 235.44 + 3600 * (uz - vz))
        if abs(fx) >= 40 or abs(fz) >= 300 or dist(expected, (fx, fz)) > 0.001:
            raise ValueError(f"Unexpected or saturated effort at step {step}")
        if not dist(data.qfrc_actuator, (fx, fz, 0, 0, 0, 0, 0, 0)) <= 1e-6:
            raise ValueError(f"Unexpected transmitted force at step {step}")
        sample = frame(step * dt, force, (ux, uz), (fx, fz))
        x, _, z = sample.support_m
        vx, vy, vz = sample.velocity_m_s
        if not (
            0.37 < x < 0.49
            and 1.20 < z < 1.80
            and abs(vx) < 0.08
            and vy == 0
            and abs(vz) < 0.35
            and 0.75 < sample.block.span_m < 0.752
        ):
            raise ValueError(f"Outside the travel envelope at step {step}")
        trace.append(sample)
    return trace


def _report(refined: bool) -> None:
    hold = run("hold", refined=refined)
    travel = run("travel", refined=refined)
    dt = travel[1].block.time_s
    stride = 2 if refined else 1
    for trace in (hold, travel):
        commands = [s.input_m_s for s in trace[1::stride] if s.input_m_s is not None]
        if _simulate(commands, refined) != trace:
            raise ValueError("Reset mismatch with recorded inputs")

    effort = hold[-1].effort_n
    tension = hold[-1].block.tension_n
    if effort is None or tension is None:
        raise ValueError("Missing hold forces")
    peak = max(s.support_m[0] for s in travel) - travel[0].support_m[0]
    swing = max(abs(s.block.position_m[0] - s.support_m[0]) for s in travel)
    before = travel[round(0.5 / dt)]
    final = travel[-1]
    descent = before.support_m[2] - final.support_m[2]
    height = final.block.position_m[2]
    if abs(descent - 0.5) > 0.0001 or not 0.299 <= height <= 0.300:
        raise ValueError("Support or block missed the vertical reference")
    lag = max(
        abs(s.support_m[2] - 1.75 - _target(i)[1])
        for i, s in enumerate(travel[::stride])
    )
    peak_force = max(s.effort_n[1] for s in travel if s.effort_n is not None)
    residual = max(
        abs(s.block.position_m[0] - 0.43) for s in travel if s.block.time_s >= 8
    )
    w, i, j, k = final.block.rotation_wxyz
    pitch = asin(2 * (i * k + w * j))
    print(f"Support travel at {dt * 1000:g} ms")
    print(
        f"  Hold    Z drive {effort[1]:.2f} N, tension {tension:.2f} N, "
        f"extension {(hold[-1].block.span_m - 0.75) * 1000:.3f} mm"
    )
    print(
        f"  Return  requested +30 mm and back, peak +{peak * 1000:.2f} mm, "
        f"peak relative X {swing * 1000:.2f} mm"
    )
    print(
        f"  Lower   requested 500 mm, support {descent * 1000:.2f} mm, "
        f"peak Z error {lag * 1000:.2f} mm, peak drive {peak_force:.2f} N"
    )
    print(
        f"  Block   centre Z {height * 1000:.3f} mm, pitch {pitch * 1000:+.3f} mrad, "
        f"last 0.5 s peak X error {residual * 1000:.3f} mm"
    )
    print("  Exact replay from reset with recorded inputs")


if __name__ == "__main__":
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    for refined in (False, True):
        _report(refined)
