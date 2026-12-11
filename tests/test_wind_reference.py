"""Actual-engine load direction, stage timing and independent interval impulse."""

from itertools import pairwise

import pytest

from brics.examples.actuation import (
    ActuationConfig,
    VelocityCommand,
    simulate_actuation,
)
from brics.examples.wind import RectangularGust, WindConfig, WindSample, simulate_wind


def check_wind_momentum(config: WindConfig, samples: list[WindSample]) -> None:
    """Check native inputs against actual motion, counting the boundary only once."""
    dt = config.actuation.time_step_s
    impulse = [0.0, 0.0, 0.0]
    support_impulse = combined_impulse = 0.0
    for left, right in pairwise(samples):
        a, b = left.actuation, right.actuation
        assert b.step_index == a.step_index + 1
        assert (
            right.wind_time_s
            == right.native_wind_time_s
            == right.application_point_time_s
            == a.time_s
        )
        assert b.tension_time_s == b.actuator_time_s == b.command_time_s == a.time_s
        assert right.native_wind_force_world_n is not None
        assert right.application_point_world_m == a.position_world_m
        assert right.native_application_point_world_m == pytest.approx(
            a.position_world_m, abs=1e-7, rel=0
        )
        assert right.native_wind_torque_world_n_m == (0, 0, 0)
        assert b.rotation_world_wxyz == pytest.approx((1, 0, 0, 0), abs=1e-7, rel=0)
        assert b.angular_velocity_world_rad_s == pytest.approx(
            (0, 0, 0), abs=1e-7, rel=0
        )
        assert b.tension_n is not None and b.tension_n > 0
        for axis in range(3):
            direction = (
                a.anchor_position_world_m[axis] - a.position_world_m[axis]
            ) / a.line_length_m
            tendon = b.tension_n * direction
            dv = (
                tendon
                + right.native_wind_force_world_n[axis]
                + (-9.81 if axis == 2 else 0)
            ) * dt
            impulse[axis] += dv
            assert b.velocity_world_m_s[axis] - a.velocity_world_m_s[
                axis
            ] == pytest.approx(dv, abs=2e-6, rel=0)
            if axis == 2:
                support = (
                    b.actuator_effort_n - 9.81 - tendon + b.joint_limit_force_n
                ) * dt
                support_impulse += support
                combined_impulse += (
                    b.actuator_effort_n - 19.62 + b.joint_limit_force_n
                ) * dt
                assert b.joint_velocity_m_s - a.joint_velocity_m_s == pytest.approx(
                    support, abs=2e-6, rel=0
                )
    first, last = samples[0].actuation, samples[-1].actuation
    for axis in range(3):
        assert last.velocity_world_m_s[axis] - first.velocity_world_m_s[
            axis
        ] == pytest.approx(impulse[axis], abs=1e-5, rel=0)
    assert last.joint_velocity_m_s - first.joint_velocity_m_s == pytest.approx(
        support_impulse, abs=1e-5, rel=0
    )
    assert last.joint_velocity_m_s + last.velocity_world_m_s[
        2
    ] - first.joint_velocity_m_s - first.velocity_world_m_s[2] == pytest.approx(
        combined_impulse, abs=2e-5, rel=0
    )


def motion_config(device: str, dt: float = 0.002) -> WindConfig:
    return WindConfig(
        ActuationConfig(
            device=device,
            time_step_s=dt,
            steps=int(5 / dt),
            commands=tuple(
                VelocityCommand(int(t / dt), v)
                for t, v in ((0.5, -0.05), (2, 0), (2.5, 0.05), (4, 0))
            ),
        ),
        0.0,
        RectangularGust(int(0.5 / dt), int(1 / dt), 0.2),
    )


def test_initial_load_is_not_an_applied_force_observation(
    simulation_device: str,
) -> None:
    config = WindConfig(ActuationConfig(device=simulation_device, steps=0), 0.2)
    (sample,) = simulate_wind(config)
    assert sample.actuation == simulate_actuation(config.actuation)[0]
    assert (
        sample.native_wind_force_world_n is sample.requested_wind_force_world_n is None
    )
    assert (
        sample.wind_time_s
        is sample.native_wind_time_s
        is sample.application_point_time_s
        is None
    )
    assert sample.wind_phase is None


@pytest.mark.parametrize("angle", [-0.05, 0.0, 0.05])
def test_zero_wind_is_exact_across_all_original_observations(
    simulation_device: str, angle: float
) -> None:
    actuation = ActuationConfig(
        device=simulation_device,
        steps=300,
        initial_angle_rad=angle,
        commands=(VelocityCommand(7, -0.05), VelocityCommand(150, 0.05)),
    )
    wind = simulate_wind(WindConfig(actuation))
    assert [s.actuation for s in wind] == simulate_actuation(actuation)
    assert all(s.native_wind_force_world_n == (0, 0, 0) for s in wind[1:])


@pytest.mark.parametrize("sign", [-1, 1])
def test_constant_load_reaches_dynamics_once_at_com_with_signed_direction(
    simulation_device: str, sign: int
) -> None:
    config = WindConfig(
        ActuationConfig(device=simulation_device, steps=3000), sign * 0.2
    )
    samples = simulate_wind(config)
    for s in samples[1:]:
        assert (
            s.requested_wind_force_world_n
            == s.applied_wind_force_world_n
            == (sign * 0.2, 0, 0)
        )
        assert s.native_wind_force_world_n == s.newton_wind_force_world_n
        assert s.native_wind_force_world_n == pytest.approx(
            (sign * 0.2, 0, 0), abs=2e-8, rel=0
        )
        assert s.newton_wind_torque_world_n_m == (0, 0, 0)
        assert s.wind_phase == "constant"
    assert samples[1].actuation.velocity_world_m_s[0] == pytest.approx(
        sign * 0.2 * 0.002, abs=2e-7, rel=0
    )
    assert max(sign * s.actuation.position_world_m[0] for s in samples) > 0.03
    assert max(abs(s.actuation.velocity_world_m_s[0]) for s in samples[2500:]) > 0.01
    check_wind_momentum(config, samples)


def test_gust_has_exact_integer_brackets_known_impulse_and_no_tail(
    simulation_device: str,
) -> None:
    config = motion_config(simulation_device)
    samples = simulate_wind(config)
    for k, sample in enumerate(samples[1:]):
        expected = 0.2 if 250 <= k < 750 else 0.0
        assert sample.requested_wind_force_world_n == (expected, 0, 0)
        assert sample.native_wind_force_world_n == pytest.approx(
            (expected, 0, 0), abs=2e-8, rel=0
        )
        assert sample.wind_phase == (
            "before-gust" if k < 250 else "gust" if k < 750 else "after-gust"
        )
    impulse = sum(s.native_wind_force_world_n[0] * 0.002 for s in samples[1:])
    assert impulse == pytest.approx(0.2 * 500 * 0.002, abs=2e-8, rel=0)
    assert samples[251].actuation.request_step_index == 250
    assert samples[751].native_wind_force_world_n == (0, 0, 0)
    assert max(abs(s.actuation.velocity_world_m_s[0]) for s in samples[751:]) > 0.02
    check_wind_momentum(config, samples)


def equilibrium_extension(force_n: float) -> float:
    """Independent soft-limit equilibrium with a finite mass sliding support."""
    from math import hypot

    # J M^-1 J^T = 1/m + cos(theta)^2/M, but regularisation uses its value
    # at the model reference pose (vertical here), A0 = 2/kg. At rest
    # a_constraint=0, so R*T = k*d*e with R=A0*(1-d)/d. Do not substitute
    # the current tilted inverse mass for MuJoCo's tendon_invweight0.
    acceleration = 2 * hypot(9.81, force_n)
    lo, hi = 0.0, 0.001
    for _ in range(60):
        e = (lo + hi) / 2
        x = e / 0.001
        d = 0.9 + 0.05 * (2 * x * x if x < 0.5 else 1 - 2 * (1 - x) ** 2)
        if d * d * e / (0.95 * 0.02) ** 2 > (1 - d) * acceleration:
            hi = e
        else:
            lo = e
    return (lo + hi) / 2


@pytest.mark.parametrize("sign", [-1, 1])
def test_explicit_static_initialisation_obeys_tilted_compliant_force_balance(
    simulation_device: str, sign: int
) -> None:
    from math import atan, atan2, cos, hypot, sin

    import newton

    from brics.examples.wind import _WindScene

    force = sign * 0.2
    config = WindConfig(ActuationConfig(device=simulation_device, steps=1000), force)
    scene = _WindScene(config)
    theta = atan(force / 9.81)
    extension = equilibrium_extension(force)
    # Private diagnostic initial state, declared explicitly, no settling or forward
    # dynamics. It does not broaden the ordinary .01 rad/preload public contract.
    q = scene.current.joint_q.numpy()
    payload_joint = next(
        i
        for i, name in enumerate(scene.model.joint_label)
        if name.endswith("payload_free")
    )
    start = int(scene.model.joint_q_start.numpy()[payload_joint])
    q[start : start + 3] = (
        (1 + extension) * sin(theta),
        0,
        -(1 + extension) * cos(theta),
    )
    scene.current.joint_q.assign(q)
    newton.eval_fk(
        scene.model, scene.current.joint_q, scene.current.joint_qd, scene.current
    )
    scene.sample = scene._sample(0)
    samples = scene.advance_wind(1)
    if simulation_device == "cpu":
        inverse_weight = scene.solver.mj_model.tendon_invweight0[0]
        jacobian = scene.solver.mj_data.ten_J.ravel()
    else:
        inverse_weight = scene.solver.mjw_model.tendon_invweight0.numpy()[0, 0]
        jacobian = scene.solver.mjw_data.ten_J.numpy()[0].ravel()
    # Unit translating masses and COM attachments make rotational columns zero.
    # Independently check both the current Jacobian and the fixed regulariser.
    assert sum(float(j) ** 2 for j in jacobian) == pytest.approx(
        1 + cos(theta) ** 2, abs=2e-7, rel=0
    )
    assert inverse_weight == pytest.approx(2, abs=2e-7, rel=0)
    samples.extend(scene.advance_wind(config.actuation.steps - 1)[1:])
    for sample in samples[1:]:
        s = sample.actuation
        angle = atan2(
            s.position_world_m[0], s.anchor_position_world_m[2] - s.position_world_m[2]
        )
        assert angle == pytest.approx(theta, abs=1e-5, rel=0)
        assert s.line_length_m - 1 == pytest.approx(extension, abs=5e-6, rel=0)
        assert s.tension_n == pytest.approx(hypot(9.81, force), rel=0.001)
        assert s.actuator_effort_n == pytest.approx(19.62, rel=0.001)
        assert max(map(abs, s.velocity_world_m_s)) < 1e-4
        assert abs(s.joint_velocity_m_s) < 1e-4
    check_wind_momentum(config, samples)


@pytest.mark.parametrize(
    "case", ["saturation", "opposing", "lower-limit", "upper-limit"]
)
def test_wind_with_servo_motion_limits_and_swing_keeps_continuous_loading(
    simulation_device: str, case: str
) -> None:
    from dataclasses import replace
    from statistics import mean

    config = motion_config(simulation_device)
    if case == "saturation":
        config = replace(
            config,
            actuation=replace(
                config.actuation, effort_limit_n=22, initial_angle_rad=0.01
            ),
        )
    elif case == "opposing":
        config = replace(
            config,
            actuation=replace(config.actuation, initial_angle_rad=-0.01, steps=3000),
            baseline_force_x_world_n=0.2,
            gust=RectangularGust(500, 500, -0.2),
        )
    else:
        sign = -1 if case == "lower-limit" else 1
        config = WindConfig(
            ActuationConfig(
                device=simulation_device,
                initial_angle_rad=sign * 0.01,
                steps=2000,
                commands=(
                    VelocityCommand(0, sign * 0.08),
                    VelocityCommand(1500, -sign * 0.05),
                    VelocityCommand(1875, 0),
                ),
            ),
            sign * 0.1,
            RectangularGust(1000, 500, sign * 0.1),
        )
    samples = simulate_wind(config)
    states = [s.actuation for s in samples]
    assert all(s.tension_n > 0 and s.loading_state == "loaded" for s in states[1:])
    assert all(abs(s.joint_position_m) <= 0.102 for s in states)
    if case == "saturation":
        assert any(s.effort_saturated and s.actuator_effort_n == 22 for s in states)
    if "limit" in case:
        assert any(
            s.joint_limit_state == ("lower" if sign < 0 else "upper") for s in states
        )
        assert abs(states[-1].joint_position_m) < 0.07
        assert states[-1].joint_limit_force_n == 0
    else:
        for lo, hi, target in (
            (1.5, 2, -0.05),
            (2.25, 2.5, 0),
            (3.5, 4, 0.05),
            (4.5, 5, 0),
        ):
            speeds = [s.joint_velocity_m_s for s in states if lo <= s.time_s <= hi]
            assert abs(mean(speeds) - target) < 0.0005
            assert max(abs(v - target) for v in speeds) < 0.001
    check_wind_momentum(config, samples)


def test_gust_timestep_gain_and_regularisation_have_separate_physical_budgets(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    from brics.examples import actuation

    baseline_config = motion_config(simulation_device)
    baseline = simulate_wind(baseline_config)
    for dt, gain, tc in (
        (0.001, 100, 0.02),
        (0.002, 80, 0.02),
        (0.002, 120, 0.02),
        (0.002, 100, 0.016),
        (0.002, 100, 0.024),
    ):
        config = motion_config(simulation_device, dt)
        with monkeypatch.context() as patch:
            patch.setattr(actuation, "_GAIN_N_S_M", gain)
            patch.setattr(actuation, "_SOLREF", (tc, 1.0))
            samples = simulate_wind(config)
        check_wind_momentum(config, samples)
        assert sum(
            s.native_wind_force_world_n[0] * dt for s in samples[1:]
        ) == pytest.approx(0.2, abs=2e-8, rel=0)
        for field in ("tension_n", "actuator_effort_n"):
            old = [getattr(s.actuation, field) for s in baseline[1:]]
            new = [getattr(s.actuation, field) for s in samples[1:]]
            assert max(new) == pytest.approx(max(old), rel=0.3)
            assert sum(new) * dt == pytest.approx(
                sum(old) * 0.002, abs=0.01 * 19.62 * 5, rel=0
            )
        for time in (2.5, 5):
            assert samples[
                round(time / dt)
            ].actuation.joint_position_m == pytest.approx(
                baseline[round(time / 0.002)].actuation.joint_position_m,
                abs=0.0005,
                rel=0,
            )
        assert max(
            abs(s.actuation.position_world_m[0]) for s in samples
        ) == pytest.approx(
            max(abs(s.actuation.position_world_m[0]) for s in baseline),
            abs=0.002,
            rel=0,
        )
        assert max(
            abs(s.actuation.velocity_world_m_s[0]) for s in samples
        ) == pytest.approx(
            max(abs(s.actuation.velocity_world_m_s[0]) for s in baseline),
            abs=0.01,
            rel=0,
        )


@pytest.mark.parametrize("increment", [0.0, 0.2])
def test_gust_can_end_at_episode_boundary_without_extra_interval(
    simulation_device: str, increment: float
) -> None:
    config = WindConfig(
        ActuationConfig(device=simulation_device, steps=20),
        0,
        RectangularGust(7, 13, increment),
    )
    samples = simulate_wind(config)
    assert len(samples) == 21
    assert samples[-1].actuation.time_s == 20 * 0.002
    assert samples[-1].wind_phase == "gust"
    assert sum(
        s.native_wind_force_world_n[0] * 0.002 for s in samples[1:]
    ) == pytest.approx(increment * 13 * 0.002, abs=2e-8 * 13 * 0.002, rel=0)
    check_wind_momentum(config, samples)
