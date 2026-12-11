"""Independent actual-engine servo references, declared before implementation.

Physical budgets: 2 um/s interval momentum, 1e-5 N s integrated momentum;
settled vertical tracking .5 mm/s worst/.1 mm/s mean, continuous positive
loading with every force within 1% of weight. These are not replay tolerances.
"""

from dataclasses import replace
from itertools import pairwise
from math import cos, dist, sin
from statistics import mean

import pytest

from brics.examples.actuation import (
    ActuationConfig,
    ActuationSample,
    VelocityCommand,
    simulate_actuation,
)


def motion_config(device: str, dt: float = 0.002) -> ActuationConfig:
    return ActuationConfig(
        device=device,
        time_step_s=dt,
        steps=int(5 / dt),
        commands=tuple(
            VelocityCommand(int(t / dt), v)
            for t, v in ((0.5, -0.05), (2, 0), (2.5, 0.05), (4, 0))
        ),
    )


def check_momentum(config: ActuationConfig, samples: list[ActuationSample]) -> None:
    impulse = [0.0, 0.0, 0.0]
    support_impulse = combined_impulse = 0.0
    for a, b in pairwise(samples):
        assert b.step_index == a.step_index + 1
        assert b.tension_time_s == b.command_time_s == b.actuator_time_s == a.time_s
        assert b.tension_n is not None and b.actuator_effort_n is not None
        assert b.joint_limit_force_n is not None
        for axis in range(3):
            inward = (
                a.anchor_position_world_m[axis] - a.position_world_m[axis]
            ) / a.line_length_m
            tendon = b.tension_n * inward
            dv = (tendon + (-9.81 if axis == 2 else 0)) * config.time_step_s
            impulse[axis] += dv
            assert b.velocity_world_m_s[axis] - a.velocity_world_m_s[
                axis
            ] == pytest.approx(dv, abs=2e-6, rel=0)
            if axis == 2:
                support_dv = (
                    b.actuator_effort_n - 9.81 - tendon + b.joint_limit_force_n
                ) * config.time_step_s
                support_impulse += support_dv
                combined_impulse += (
                    b.actuator_effort_n - 19.62 + b.joint_limit_force_n
                ) * config.time_step_s
                assert b.anchor_velocity_world_m_s[2] - a.anchor_velocity_world_m_s[
                    2
                ] == pytest.approx(support_dv, abs=2e-6, rel=0)
    for axis in range(3):
        assert samples[-1].velocity_world_m_s[axis] - samples[0].velocity_world_m_s[
            axis
        ] == pytest.approx(impulse[axis], abs=1e-5, rel=0)
    assert samples[-1].anchor_velocity_world_m_s[2] - samples[
        0
    ].anchor_velocity_world_m_s[2] == pytest.approx(support_impulse, abs=1e-5, rel=0)
    combined_change = sum(
        (getattr(samples[-1], name)[2] - getattr(samples[0], name)[2])
        for name in ("velocity_world_m_s", "anchor_velocity_world_m_s")
    )
    assert combined_change == pytest.approx(combined_impulse, abs=2e-5, rel=0)


def equilibrium_extension() -> float:
    # Independent scalar soft-limit balance. Both bodies move, so the free
    # relative acceleration is 2g, unlike the fixed support's g.
    lo, hi = 0.0, 0.001
    for _ in range(60):
        e = (lo + hi) / 2
        x = e / 0.001
        d = 0.9 + 0.05 * (2 * x * x if x < 0.5 else 1 - 2 * (1 - x) ** 2)
        if d * d * e / (0.95 * 0.02) ** 2 > (1 - d) * 2 * 9.81:
            hi = e
        else:
            lo = e
    return (lo + hi) / 2


@pytest.mark.parametrize("angle", [-0.05, 0, 0.05])
def test_initial_state_has_no_hidden_step_or_fabricated_input_force(
    simulation_device: str, angle: float
) -> None:
    (s,) = simulate_actuation(
        ActuationConfig(device=simulation_device, steps=0, initial_angle_rad=angle)
    )
    assert s.step_index == 0 and s.time_s == 0
    assert s.anchor_position_world_m == (0, 0, 0)
    assert s.anchor_velocity_world_m_s == s.velocity_world_m_s == (0, 0, 0)
    assert s.joint_position_m == s.joint_velocity_m_s == 0
    assert s.position_world_m == pytest.approx(
        (1.0004 * sin(angle), 0, -1.0004 * cos(angle)), abs=1e-7, rel=0
    )
    assert s.rotation_world_wxyz == (1, 0, 0, 0)
    assert s.angular_velocity_world_rad_s == (0, 0, 0)
    assert (
        s.tension_n
        is s.actuator_effort_n
        is s.native_input_m_s
        is s.command_time_s
        is None
    )


def test_zero_command_supports_both_weights_and_two_mass_compliance(
    simulation_device: str,
) -> None:
    config = ActuationConfig(device=simulation_device, steps=1000)
    samples = simulate_actuation(config)
    for s in samples[750:]:
        assert s.line_length_m == pytest.approx(
            1 + equilibrium_extension(), abs=5e-6, rel=0
        )
        assert s.tension_n == pytest.approx(9.81, rel=0.001)
        assert s.actuator_effort_n == pytest.approx(19.62, rel=0.001)
        assert abs(s.anchor_velocity_world_m_s[2]) < 1e-4
        assert abs(s.velocity_world_m_s[2]) < 1e-4
        assert abs(s.anchor_position_world_m[2]) < 1e-4
    check_momentum(config, samples)


def test_lower_stop_return_and_hold_have_continuous_loading(
    simulation_device: str,
) -> None:
    config = motion_config(simulation_device)
    samples = simulate_actuation(config)
    for lo, hi, speed in ((1.5, 2, -0.05), (2.25, 2.5, 0), (3.5, 4, 0.05), (4.5, 5, 0)):
        tail = [s for s in samples if lo <= s.time_s <= hi]
        for name in ("anchor_velocity_world_m_s", "velocity_world_m_s"):
            velocities = [getattr(s, name)[2] for s in tail]
            assert abs(mean(velocities) - speed) < 1e-4
            assert max(abs(v - speed) for v in velocities) < 5e-4
        for name in ("anchor_position_world_m", "position_world_m"):
            assert getattr(tail[-1], name)[2] - getattr(tail[0], name)[
                2
            ] == pytest.approx(speed * (hi - lo), abs=1e-4, rel=0)
        assert (
            max(s.line_length_m for s in tail) - min(s.line_length_m for s in tail)
            < 1e-5
        )
        for s in tail:
            assert s.tension_n is not None and s.tension_n > 0
            assert s.tension_n == pytest.approx(9.81, rel=0.01)
            assert s.actuator_effort_n == pytest.approx(19.62, rel=0.01)
            assert abs(s.anchor_velocity_world_m_s[2] - s.velocity_world_m_s[2]) < 5e-4
    assert all(s.tension_n is not None and s.tension_n > 0 for s in samples[1:])
    assert samples[1000].anchor_position_world_m[2] < -0.07
    check_momentum(config, samples)


@pytest.mark.parametrize("sign", [-1, 1], ids=["lower", "upper"])
def test_requests_saturate_both_soft_limits_react_and_inward_command_recovers(
    simulation_device: str, sign: int
) -> None:
    config = ActuationConfig(
        device=simulation_device,
        steps=2000,
        commands=(
            VelocityCommand(0, sign * 0.08),
            VelocityCommand(1500, -sign * 0.05),
            VelocityCommand(1875, 0),
        ),
    )
    samples = simulate_actuation(config)
    assert max(sign * s.joint_position_m for s in samples) <= 0.102
    tail = samples[1250:1501]
    assert min(sign * s.joint_position_m for s in tail) > 0.1
    for s in tail:
        assert s.requested_velocity_z_world_m_s == sign * 0.08
        assert s.applied_velocity_z_world_m_s == sign * 0.05
        assert s.native_input_m_s == pytest.approx(sign * 0.05, abs=1e-8, rel=0)
        assert s.speed_limited
        assert s.joint_limit_force_n is not None and sign * s.joint_limit_force_n < 0
        assert s.joint_limit_state == ("lower" if sign < 0 else "upper")
        assert abs(s.joint_velocity_m_s) < 1e-4
    assert sign * samples[-1].joint_position_m < 0.07
    assert samples[-1].joint_limit_force_n == 0
    check_momentum(config, samples)


def test_effort_saturation_exposes_untrackable_command_change(
    simulation_device: str,
) -> None:
    config = replace(motion_config(simulation_device), effort_limit_n=22)
    samples = simulate_actuation(config)
    saturated = [s for s in samples if s.effort_saturated]
    assert saturated
    assert all(s.actuator_effort_n == 22 for s in saturated)
    assert any(
        abs(s.joint_velocity_m_s - s.applied_velocity_z_world_m_s) > 0.001
        for s in saturated
    )
    assert all(
        s.actuator_effort_n is not None and abs(s.actuator_effort_n) <= 22
        for s in samples[1:]
    )
    check_momentum(config, samples)


@pytest.mark.parametrize("angle", [-0.05, 0.05])
def test_swinging_payload_keeps_off_axis_dynamics_and_vector_balance(
    simulation_device: str, angle: float
) -> None:
    config = replace(motion_config(simulation_device), initial_angle_rad=angle)
    samples = simulate_actuation(config)
    assert max(abs(s.position_world_m[0]) for s in samples) > 0.045
    assert any(s.position_world_m[0] * angle < 0 for s in samples)
    for s in samples:
        assert abs(s.position_world_m[1]) < 1e-7
        assert abs(s.position_world_m[0]) < 0.06
        assert s.anchor_position_world_m[:2] == (0, 0)
        assert dist(s.anchor_position_world_m, (0, 0, s.joint_position_m)) < 1e-7
        assert s.anchor_velocity_world_m_s[2] == pytest.approx(
            s.joint_velocity_m_s, abs=1e-8, rel=0
        )
    check_momentum(config, samples)


def test_native_servo_reads_real_joint_velocity_and_direct_control(
    simulation_device: str,
) -> None:
    import newton

    from brics.examples.actuation import _ActuationScene

    config = ActuationConfig(
        device=simulation_device, steps=1, commands=(VelocityCommand(0, 0.03),)
    )
    scene = _ActuationScene(config)
    velocity = scene.current.joint_qd.numpy()
    velocity[scene.qd_index] = 0.01
    scene.current.joint_qd.assign(velocity)
    newton.eval_fk(
        scene.model, scene.current.joint_q, scene.current.joint_qd, scene.current
    )
    scene.sample = scene._sample(0)
    # These unrelated targets and stale native ctrl must not override CTRL_DIRECT.
    scene.control.joint_target_q.fill_(0.5)
    scene.control.joint_target_qd.fill_(-0.2)
    if simulation_device == "cpu":
        scene.solver.mj_data.ctrl[:] = -0.05
    else:
        scene.solver.mjw_data.ctrl.fill_(-0.05)
    samples = scene.advance(1)
    s = samples[-1]
    assert s.actuator_effort_n == pytest.approx(
        19.62 + 100 * (0.03 - 0.01), abs=1e-5, rel=0
    )
    assert s.generalised_actuation_n == s.actuator_effort_n
    assert s.joint_velocity_m_s != pytest.approx(0.03, abs=0.001)
    check_momentum(config, samples)


def test_timestep_and_servo_regularisation_sensitivity(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    from brics.examples import actuation

    baseline_config = motion_config(simulation_device)
    baseline = simulate_actuation(baseline_config)
    variants = []
    variants.append(
        (
            motion_config(simulation_device, 0.001),
            simulate_actuation(motion_config(simulation_device, 0.001)),
        )
    )
    for gain in (80.0, 120.0):
        with monkeypatch.context() as patch:
            patch.setattr(actuation, "_GAIN_N_S_M", gain)
            variants.append((baseline_config, simulate_actuation(baseline_config)))
    for tc in (0.016, 0.024):
        with monkeypatch.context() as patch:
            patch.setattr(actuation, "_SOLREF", (tc, 1.0))
            variants.append((baseline_config, simulate_actuation(baseline_config)))
    for config, samples in variants:
        check_momentum(config, samples)
        for name in ("tension_n", "actuator_effort_n"):
            original = [getattr(s, name) for s in baseline[1:]]
            candidate = [getattr(s, name) for s in samples[1:]]
            assert max(candidate) == pytest.approx(max(original), rel=0.3)
            assert sum(candidate) * config.time_step_s == pytest.approx(
                sum(original) * baseline_config.time_step_s, abs=0.01 * 19.62 * 5, rel=0
            )
        for t in (2.5, 5.0):
            assert samples[
                int(t / config.time_step_s)
            ].joint_position_m == pytest.approx(
                baseline[int(t / 0.002)].joint_position_m, abs=0.0005, rel=0
            )
        for lo, hi, speed in ((1.5, 2, -0.05), (3.5, 4, 0.05), (4.5, 5, 0)):
            tail = [s for s in samples if lo <= s.time_s <= hi]
            for s in tail:
                assert s.tension_n == pytest.approx(9.81, rel=0.01)
                assert abs(s.velocity_world_m_s[2] - speed) < 0.0005
                assert abs(s.joint_velocity_m_s - speed) < 0.0005


def test_schedule_updates_only_at_declared_boundaries_and_holds_after_end(
    simulation_device: str,
) -> None:
    config = ActuationConfig(
        device=simulation_device,
        steps=80,
        commands=(
            VelocityCommand(7, -1e300),
            VelocityCommand(37, 0.03),
            VelocityCommand(50, 0),
        ),
    )
    samples = simulate_actuation(config)
    for k, s in enumerate(samples[1:]):
        expected = 0 if k < 7 else -1e300 if k < 37 else 0.03 if k < 50 else 0
        assert s.requested_velocity_z_world_m_s == expected
        assert s.applied_velocity_z_world_m_s == max(-0.05, min(0.05, expected))
        assert s.request_step_index == (
            0 if k < 7 else 7 if k < 37 else 37 if k < 50 else 50
        )
        assert s.schedule_index == (
            -1 if k < 7 else 0 if k < 37 else 1 if k < 50 else 2
        )
    check_momentum(config, samples)


@pytest.mark.parametrize("sign", [-1, 1])
def test_travel_refinement_and_limit_regularisation_remain_bounded(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch, sign: int
) -> None:
    from brics.examples import actuation

    baseline = None
    for dt, tc in ((0.002, 0.02), (0.001, 0.02), (0.002, 0.016), (0.002, 0.024)):
        config = ActuationConfig(
            device=simulation_device,
            time_step_s=dt,
            steps=int(4 / dt),
            commands=(
                VelocityCommand(0, sign * 0.08),
                VelocityCommand(int(3 / dt), -sign * 0.05),
            ),
        )
        with monkeypatch.context() as patch:
            patch.setattr(actuation, "_SOLREF", (tc, 1.0))
            samples = simulate_actuation(config)
        check_momentum(config, samples)
        assert max(sign * s.joint_position_m for s in samples) <= 0.102
        assert sign * samples[-1].joint_position_m < 0.06
        assert all(s.tension_n is not None and s.tension_n > 0 for s in samples[1:])
        peak_tension = max(s.tension_n for s in samples[1:])
        peak_limit = max(abs(s.joint_limit_force_n) for s in samples[1:])
        entry = next(
            s.actuator_time_s for s in samples[1:] if s.joint_limit_state != "none"
        )
        if baseline is None:
            baseline = (peak_tension, peak_limit, entry)
        else:
            assert peak_tension == pytest.approx(baseline[0], rel=0.3)
            assert peak_limit == pytest.approx(baseline[1], rel=0.3)
            if tc == 0.02:
                assert abs(entry - baseline[2]) <= 0.004


def test_maximum_episode_duration_uses_absolute_clock(simulation_device: str) -> None:
    config = ActuationConfig(device=simulation_device, time_step_s=0.001, steps=6000)
    samples = simulate_actuation(config)
    assert (
        samples[-1].time_s == 6
        and samples[-1].tension_time_s == 5999 * config.time_step_s
    )
    check_momentum(config, samples)
