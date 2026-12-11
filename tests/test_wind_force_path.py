"""Pinned engine wrench diagnostics distinguish COM, origin, frame and channels.

A rotated free body with a known COM offset avoids conventions coinciding as they
 do in the public scene. This is not a public body or application-point API.
"""

from typing import Any

import pytest


@pytest.mark.parametrize("offcentre", [False, True], ids=["com", "body-origin"])
@pytest.mark.parametrize("channel", ["body", "joint", "both"])
def test_native_world_com_wrench_and_channel_transfer(
    simulation_device: str, offcentre: bool, channel: str
) -> None:
    import newton
    import numpy as np
    import warp as wp

    builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0, 0, 0))
    builder.add_mjcf("""<mujoco><option gravity="0 0 0"/><worldbody>
      <body name="offset" pos="2 3 4" quat=".7071067811865476 0 0 .7071067811865476">
        <freejoint/><inertial pos=".1 0 0" mass="1" diaginertia=".004 .004 .004"/>
      </body></worldbody></mujoco>""")
    model = builder.finalize(device=simulation_device)
    solver = newton.solvers.SolverMuJoCo(
        model,
        use_mujoco_cpu=simulation_device == "cpu",
        integrator="euler",
        disable_contacts=True,
        update_data_interval=1,
    )
    current, following, control = model.state(), model.state(), model.control()
    newton.eval_fk(model, current.joint_q, current.joint_qd, current)
    body = next(i for i, name in enumerate(model.body_label) if name.endswith("offset"))
    native_body = int(np.flatnonzero(solver.mjc_body_to_newton.numpy()[0] == body)[0])
    initial_rotation = current.body_q.numpy()[body, 3:].copy()
    for k in range(5):
        pose = current.body_q.numpy()[body].copy()
        velocity = current.body_qd.numpy()[body].copy()
        com = np.asarray(
            wp.transform_point(
                wp.transform(*pose), wp.vec3(*model.body_com.numpy()[body])
            ),
            dtype=float,
        )
        if k == 0:
            assert com == pytest.approx((2, 3.1, 4), abs=2e-7, rel=0)
            assert com != pytest.approx(pose[:3], abs=0.01)
        point = pose[:3] if offcentre else com
        force = np.array([0.2 if k < 3 else 0, 0, 0])
        torque = np.cross(point - com, force)
        wrench = np.r_[force, torque]
        current.clear_forces()
        control.joint_f.zero_()
        if channel in ("body", "both"):
            buffer = current.body_f.numpy()
            buffer[body] = wrench
            current.body_f.assign(buffer)
        if channel in ("joint", "both"):
            control.joint_f.assign(wrench)
        if simulation_device == "cpu":
            solver.mj_data.xfrc_applied[:] = 9
            solver.mj_data.qfrc_applied[:] = 9
        else:
            solver.mjw_data.xfrc_applied.fill_(wp.spatial_vector(9, 9, 9, 9, 9, 9))
            solver.mjw_data.qfrc_applied.fill_(9)
        solver.step(current, following, control, None, 0.002)
        if simulation_device == "cpu":
            native = solver.mj_data.xfrc_applied[native_body]
            generalised = solver.mj_data.qfrc_applied
        else:
            native = solver.mjw_data.xfrc_applied.numpy()[0, native_body]
            generalised = solver.mjw_data.qfrc_applied.numpy()[0]
        # Free-joint joint_f adds to xfrc, not qfrc: no accidental second route.
        assert generalised == pytest.approx(np.zeros(6), abs=0, rel=0)
        assert native == pytest.approx(
            wrench * (2 if channel == "both" else 1), abs=2e-8, rel=0
        )
        dv = following.body_qd.numpy()[body] - velocity
        # With rotating offset COM, endpoint conversion includes Euler kinematic
        # error. The off-centre momentum reference uses the first interval at rest;
        # repeated application/removal momentum is checked on the COM load.
        if k == 0 or not offcentre:
            assert dv[:3] == pytest.approx(native[:3] * 0.002, abs=2e-7, rel=0)
            assert 0.004 * dv[3:] == pytest.approx(native[3:] * 0.002, abs=2e-8, rel=0)
        if not offcentre:
            assert following.body_qd.numpy()[body, 3:] == pytest.approx(
                (0, 0, 0), abs=1e-7, rel=0
            )
            assert following.body_q.numpy()[body, 3:] == pytest.approx(
                initial_rotation, abs=1e-7, rel=0
            )
        elif k == 0:
            assert native[5] > 0.019
            assert dv[5] > 0.009
        current, following = following, current


def test_wind_is_payload_only_and_generalised_channel_stays_zero(
    simulation_device: str,
) -> None:
    from brics.examples.actuation import ActuationConfig
    from brics.examples.wind import WindConfig, _WindScene

    scene = _WindScene(
        WindConfig(ActuationConfig(device=simulation_device, steps=8), 0.2)
    )
    scene.advance_wind(8)
    if simulation_device == "cpu":
        native = scene.solver.mj_data.xfrc_applied
        generalised = scene.solver.mj_data.qfrc_applied
    else:
        native = scene.solver.mjw_data.xfrc_applied.numpy()[0]
        generalised = scene.solver.mjw_data.qfrc_applied.numpy()[0]
    assert all(value == 0 for value in generalised)
    for body, wrench in enumerate(native):
        assert tuple(wrench) == pytest.approx(
            (0.2 if body == scene.native_payload_id else 0, 0, 0, 0, 0, 0),
            abs=2e-8,
            rel=0,
        )


@pytest.mark.parametrize("fault", ["nonfinite", "doubled", "torque", "point"])
def test_invalid_native_wind_is_a_failed_execution(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    import newton

    from brics.examples.actuation import ActuationConfig
    from brics.examples.free_fall import SimulationError
    from brics.examples.wind import WindConfig, simulate_wind

    original = newton.solvers.SolverMuJoCo.step

    def corrupt(self: Any, *args: Any) -> None:
        original(self, *args)
        if simulation_device == "cpu":
            values = self.mj_data.xfrc_applied.copy()
        else:
            values = self.mjw_data.xfrc_applied.numpy()
        if fault == "nonfinite":
            values[...] = float("nan")
        elif fault == "doubled":
            values *= 2
        elif fault == "torque":
            values[..., 5] = 0.1
        if simulation_device == "cpu":
            self.mj_data.xfrc_applied[:] = values
            if fault == "point":
                self.mj_data.xipos[:] = float("nan")
        else:
            self.mjw_data.xfrc_applied.assign(values)
            if fault == "point":
                self.mjw_data.xipos.fill_(float("nan"))

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", corrupt)
    with pytest.raises(SimulationError, match="wind"):
        simulate_wind(
            WindConfig(ActuationConfig(device=simulation_device, steps=2), 0.2)
        )
