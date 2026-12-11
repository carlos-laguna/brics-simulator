"""Native contact response and independent force/momentum references."""

from dataclasses import replace
from itertools import pairwise
from math import acos, sqrt

import pytest

from brics.examples.actuation import ActuationConfig
from brics.examples.contact import (
    ContactConfig,
    ContactSample,
    _ContactScene,
    contact_reference,
    simulate_contact,
)
from brics.examples.wind import WindConfig, simulate_wind


def check_contact_momentum(config: ContactConfig, samples: list[ContactSample]) -> None:
    """Use actual native loads and independent force-stage lever arms."""
    import numpy as np

    dt = config.wind.actuation.time_step_s
    total = np.zeros(3)
    angular = np.zeros(3)
    support = 0.0
    for left, right in pairwise(samples):
        a, b = left.wind.actuation, right.wind.actuation
        assert right.contact_time_s == a.time_s
        assert right.contacts is not None
        contact_force = np.zeros(3)
        torque = np.zeros(3)
        for c in right.contacts:
            f = np.asarray(c.force_on_payload_world_n)
            contact_force += f
            torque += np.cross(np.asarray(c.point_world_m) - c.payload_com_world_m, f)
            assert c.moment_on_payload_world_n_m == (0, 0, 0)
            assert c.impulse_on_payload_world_n_s == pytest.approx(f * dt, abs=1e-15)
            assert c.relative_velocity_world_m_s == pytest.approx(
                np.asarray(c.payload_point_velocity_world_m_s)
                - c.fixture_point_velocity_world_m_s,
                abs=1e-15,
            )
            expected_point_velocity = np.asarray(a.velocity_world_m_s) + np.cross(
                a.angular_velocity_world_rad_s,
                np.asarray(c.point_world_m) - a.position_world_m,
            )
            assert c.payload_point_velocity_world_m_s == pytest.approx(
                expected_point_velocity, abs=2e-6, rel=0
            )
            normal = np.asarray(c.normal_towards_payload_world)
            assert np.dot(f, normal) == pytest.approx(c.normal_force_n, abs=1e-6)
        direction = (
            np.asarray(a.anchor_position_world_m) - a.position_world_m
        ) / a.line_length_m
        tendon = b.tension_n * direction
        force = (
            np.array([0, 0, -9.81])
            + right.wind.native_wind_force_world_n
            + tendon
            + contact_force
        )
        change = np.asarray(b.velocity_world_m_s) - a.velocity_world_m_s
        assert change == pytest.approx(force * dt, abs=2e-6, rel=0)
        angular_change = 0.004 * (
            np.asarray(b.angular_velocity_world_rad_s) - a.angular_velocity_world_rad_s
        )
        # Spherical declared COM inertia: I is rotation-invariant. Native
        # float32 inertial diagonalisation is checked separately below.
        assert angular_change == pytest.approx(torque * dt, abs=2e-7, rel=0)
        support_force = b.actuator_effort_n - 9.81 - tendon[2] + b.joint_limit_force_n
        assert b.joint_velocity_m_s - a.joint_velocity_m_s == pytest.approx(
            support_force * dt, abs=2e-6, rel=0
        )
        total += force * dt
        angular += torque * dt
        support += support_force * dt
    first, last = samples[0].wind.actuation, samples[-1].wind.actuation
    delta = np.asarray(last.velocity_world_m_s) - first.velocity_world_m_s
    assert delta == pytest.approx(total, abs=1e-5, rel=0)
    assert 0.004 * (
        np.asarray(last.angular_velocity_world_rad_s)
        - first.angular_velocity_world_rad_s
    ) == pytest.approx(angular, abs=2e-6, rel=0)
    ds = last.joint_velocity_m_s - first.joint_velocity_m_s
    assert ds == pytest.approx(support, abs=1e-5, rel=0)
    assert ds + delta[2] == pytest.approx(support + total[2], abs=2e-5, rel=0)


def test_native_construction_keeps_inertia_com_and_collision_pairs(
    simulation_device: str,
) -> None:
    import numpy as np

    from brics.examples.wind import _WindScene

    config = contact_reference("seat", device=simulation_device, steps=0)
    scene, original = _ContactScene(config), _WindScene(config.wind)
    m, old = scene.solver.mj_model, original.solver.mj_model
    import mujoco

    assert m.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)
    assert m.opt.tolerance == 1e-12 and old.opt.tolerance == 1e-8
    if simulation_device != "cpu":
        assert scene.solver.mjw_model.opt.disableflags & int(
            mujoco.mjtDisableBit.mjDSBL_NATIVECCD
        )
        assert float(scene.solver.mjw_model.opt.tolerance.numpy()[0]) == pytest.approx(
            1e-12, rel=1e-7, abs=0
        )
    assert m.body_mass == pytest.approx(old.body_mass, abs=0, rel=0)
    assert m.body_inertia == pytest.approx(old.body_inertia, abs=0, rel=0)
    assert m.body_ipos == pytest.approx(np.zeros((3, 3)), abs=0)
    assert m.body_mass[1:] == pytest.approx([1, 1], abs=1e-7, rel=0)
    # Four float32 ulps bound the existing native eigensolver conversion.
    assert m.body_inertia[1:] == pytest.approx(np.full((2, 3), 0.004), abs=2e-9, rel=0)
    assert m.ngeom == 6
    assert list(m.geom_condim) == [1] * 6
    assert not m.geom_margin.any() and not m.geom_gap.any()
    assert not m.geom_friction.any()
    assert m.geom_size[scene.payload_geom_id] == pytest.approx([0.05] * 3, abs=1e-8)
    for i in range(m.ngeom):
        for j in range(i + 1, m.ngeom):
            collides = bool(
                m.geom_contype[i] & m.geom_conaffinity[j]
                or m.geom_contype[j] & m.geom_conaffinity[i]
            )
            assert collides == (scene.payload_geom_id in (i, j))
    sample = scene.contact_sample
    assert sample.contacts is None and sample.contact_time_s is None
    assert sample.events == () and sample.seating_dwell_s == 0
    assert sample.geometry[0].signed_axis_gap_m == pytest.approx(0.02, abs=2e-7)
    assert sample.wind.actuation.velocity_world_m_s == (0, 0, 0)


def test_held_payload_above_fixture_has_contact_free_dynamics(
    simulation_device: str,
) -> None:
    config = ContactConfig(
        WindConfig(ActuationConfig(device=simulation_device, steps=100))
    )
    samples = simulate_contact(config)
    assert [s.wind for s in samples] == simulate_wind(config.wind)
    assert all(s.contacts == () for s in samples[1:])
    assert samples[-1].outcome == "unsuccessful"


def test_clean_seating_is_continuous_partial_load_transfer_without_a_stop(
    simulation_device: str,
) -> None:
    config = contact_reference("seat", device=simulation_device)
    samples = simulate_contact(config)
    assert samples[-1].outcome == "seated"
    assert samples[-1].seating_dwell_s >= 0.5
    assert len(samples[-1].events) == 1
    assert samples[-1].events[0].surface == "seat"
    assert samples[-1].events[0].is_open
    assert max(len(s.contacts or ()) for s in samples) >= 4
    for s in samples[1000:]:
        a = s.wind.actuation
        load = sum(c.force_on_payload_world_n[2] for c in s.contacts)
        assert load == pytest.approx(2, abs=0.02)
        assert a.tension_n == pytest.approx(7.81, abs=0.02)
        assert a.actuator_effort_n == pytest.approx(17.62, abs=0.02)
        assert a.joint_limit_force_n == 0
        assert abs(a.joint_position_m) < 0.09
        assert sqrt(sum(v * v for v in a.velocity_world_m_s)) < 0.001
        assert abs(a.joint_velocity_m_s) < 0.001
    check_contact_momentum(config, samples)


@pytest.mark.parametrize("sign", [-1, 1])
def test_rim_strike_is_valid_unsuccessful_and_has_signed_angular_response(
    simulation_device: str, sign: int
) -> None:
    config = replace(
        contact_reference("rim", device=simulation_device),
        fixture_offset_x_m=sign * 0.11,
    )
    samples = simulate_contact(config)
    assert samples[-1].outcome == "rim-strike"
    assert samples[-1].seating_dwell_s == 0
    assert any(
        c.surface.startswith("rim") and c.normal_force_n > 0
        for s in samples
        for c in s.contacts or ()
    )
    assert sign * samples[-1].wind.actuation.angular_velocity_world_rad_s[1] < -0.1
    assert 2 * acos(abs(samples[-1].wind.actuation.rotation_world_wxyz[0])) < 0.5
    check_contact_momentum(config, samples)


def test_compliant_load_sharing_equilibrium_from_native_row_regularisation(
    simulation_device: str,
) -> None:
    """At rest R*f=aref, with reference inverse weights 2 (tendon), 1 (normal).

    Four symmetric contact points each carry .5 N; their moments cancel. The
    current coupled Jacobian also includes rotational lever arms, independently
    of the reference inverse weights used in the native regularisation.
    """
    import newton
    import numpy as np

    def extension(force: float, inverse_weight: float) -> float:
        lo, hi = 0.0, 0.001
        for _ in range(60):
            e = (lo + hi) / 2
            x = e / 0.001
            d = 0.9 + 0.05 * (2 * x * x if x < 0.5 else 1 - 2 * (1 - x) ** 2)
            residual = d * d * e / (0.95 * 0.02) ** 2 - (1 - d) * inverse_weight * force
            if residual > 0:
                hi = e
            else:
                lo = e
        return (lo + hi) / 2

    config = contact_reference("seat", device=simulation_device, steps=100)
    scene = _ContactScene(config)
    tendon_e, penetration = extension(7.81, 2), extension(0.5, 1)
    z = -1.0204 - penetration
    q = scene.current.joint_q.numpy().copy()
    q[scene.q_index] = z + 1 + tendon_e
    q[3] = z
    scene.current.joint_q.assign(q)
    newton.eval_fk(
        scene.model, scene.current.joint_q, scene.current.joint_qd, scene.current
    )
    scene.sample = scene._sample(0)
    scene.contact_sample = scene._observe_contact(0, None)
    samples = scene.advance_contact(100)
    m = scene.solver.mj_model
    assert m.tendon_invweight0[0] == pytest.approx(2, abs=1e-7)
    assert m.body_invweight0[scene.native_payload_id, 0] == pytest.approx(1, abs=1e-7)
    for sample in samples[1:]:
        a = sample.wind.actuation
        assert a.tension_n == pytest.approx(7.81, abs=0.02)
        assert sum(c.normal_force_n for c in sample.contacts) == pytest.approx(
            2, abs=0.02
        )
        assert a.line_length_m - 1 == pytest.approx(tendon_e, abs=5e-6)
        assert np.linalg.norm(a.velocity_world_m_s) < 1e-4
        assert np.linalg.norm(a.angular_velocity_world_rad_s) < 1e-4
    check_contact_momentum(config, samples)


def test_rotated_contact_frame_offcentre_moment_and_frictionless_slip(
    simulation_device: str,
) -> None:
    """Private two-contact inclined-plane diagnostic, not a public fixture API."""
    from math import cos, sin

    import mujoco
    import mujoco_warp
    import newton
    import numpy as np
    import warp as wp

    angle = 0.4
    normal = np.array([sin(angle), 0, cos(angle)])
    centre = normal * (0.05 * (sin(angle) + cos(angle)) - 0.0001)
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0, 0, 0))
    builder.add_mjcf(f'''<mujoco><option gravity="0 0 0"/>
      <default><geom condim="1" friction="0 0 0" margin="0" gap="0" solref=".02 1" solimp=".9 .95 .001 .5 2"/></default>
      <worldbody><geom name="incline" type="plane" size="1 1 .01" quat="{cos(angle / 2)} 0 {sin(angle / 2)} 0"/>
      <body name="payload" pos="{" ".join(map(str, centre))}" quat=".7071067811865476 0 0 .7071067811865476">
      <freejoint/><inertial pos="0 0 0" mass="1" diaginertia=".004 .004 .004"/>
      <geom name="box" type="box" size=".05 .05 .05"/></body></worldbody></mujoco>''')
    model = builder.finalize(device=simulation_device)
    solver = newton.solvers.SolverMuJoCo(
        model,
        use_mujoco_cpu=simulation_device == "cpu",
        integrator="euler",
        solver="newton",
        iterations=100,
        tolerance=1e-8,
        update_data_interval=1,
        nconmax=32,
        njmax=64,
    )
    current, following, control = model.state(), model.state(), model.control()
    current.joint_qd.assign([0, 0.02, 0, 0, 0, 0])
    newton.eval_fk(model, current.joint_q, current.joint_qd, current)
    body = next(i for i, n in enumerate(model.body_label) if n.endswith("payload"))
    before = current.body_qd.numpy()[body].copy()
    point_com = current.body_q.numpy()[body, :3].copy()
    current.clear_forces()
    solver.step(current, following, control, None, 0.002)
    if simulation_device == "cpu":
        data = solver.mj_data
        count = data.ncon
        frames = data.contact.frame.reshape(-1, 3, 3)
        points = data.contact.pos
        contact_forces = []
        for i in range(count):
            f = np.zeros(6)
            mujoco.mj_contactForce(solver.mj_model, data, i, f)
            contact_forces.append(f)
    else:
        data = solver.mjw_data
        count = int(data.nacon.numpy()[0])
        frames = data.contact.frame.numpy()
        points = data.contact.pos.numpy()
        with wp.ScopedDevice(simulation_device):
            indices = wp.array(list(range(count)), dtype=wp.int32)
            forces = wp.zeros(count, dtype=wp.spatial_vector)
            mujoco_warp.contact_force(solver.mjw_model, data, indices, False, forces)
            contact_forces = forces.numpy()
    assert count >= 2
    aggregate = np.zeros(3)
    torque = np.zeros(3)
    for i, f in enumerate(contact_forces):
        assert f[0] > 0 and tuple(f[1:]) == (0, 0, 0, 0, 0)
        assert frames[i, 0] == pytest.approx(normal, abs=2e-7)
        force = frames[i].T @ f[:3]
        aggregate += force
        torque += np.cross(points[i] - point_com, force)
    dv = following.body_qd.numpy()[body] - before
    assert dv[:3] == pytest.approx(aggregate * 0.002, abs=2e-6, rel=0)
    assert 0.004 * dv[3:] == pytest.approx(torque * 0.002, abs=2e-7, rel=0)
    assert dv[4] > 0.001
    assert following.body_qd.numpy()[body, 1] == pytest.approx(0.02, abs=1e-8)


def test_actual_native_com_inertia_and_world_angular_momentum(
    simulation_device: str,
) -> None:
    """Use measured principal inertia and its frame, including Euler rotation."""
    from typing import Any

    import numpy as np

    def rotation(quaternion: Any) -> Any:
        q = np.asarray(quaternion, dtype=float)
        w, x, y, z = q / np.linalg.norm(q)
        return np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )

    config = contact_reference("rim", device=simulation_device)
    scene = _ContactScene(config)
    m, body = scene.solver.mj_model, scene.native_payload_id
    inertia_rotation = rotation(m.body_iquat[body])
    body_inertia = inertia_rotation @ np.diag(m.body_inertia[body]) @ inertia_rotation.T
    assert np.linalg.eigvalsh(body_inertia) == pytest.approx(
        m.body_inertia[body], abs=2e-9
    )
    rows = scene.advance_contact(config.wind.actuation.steps)
    errors = []
    for a, b in pairwise(rows):
        momentum = []
        for row in (a, b):
            state = row.wind.actuation
            r = rotation(state.rotation_world_wxyz)
            momentum.append(r @ body_inertia @ r.T @ state.angular_velocity_world_rad_s)
        torque = np.asarray(b.wind.native_wind_torque_world_n_m)
        for point in b.contacts:
            torque = (
                torque
                + np.cross(
                    np.asarray(point.point_world_m) - point.payload_com_world_m,
                    point.force_on_payload_world_n,
                )
                + point.moment_on_payload_world_n_m
            )
        error = momentum[1] - momentum[0] - torque * config.wind.actuation.time_step_s
        assert error == pytest.approx(np.zeros(3), abs=2e-7, rel=0)
        errors.append(error)
    assert np.sum(errors, axis=0) == pytest.approx(np.zeros(3), abs=2e-6, rel=0)
