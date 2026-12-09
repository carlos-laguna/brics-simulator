"""Engine reference cases for a body falling under constant gravity without contact."""

import pytest


@pytest.mark.parametrize(
    "initial_velocity_z_m_s",
    [
        pytest.param(0.0, id="released-from-rest"),
        pytest.param(2.0, id="initially-rising"),
        pytest.param(-2.0, id="initially-falling"),
    ],
)
@pytest.mark.parametrize(
    ("time_step_s", "steps"),
    [
        # Each row runs the same test for 0.40 s. The ID labels one step in ms.
        pytest.param(0.01, 40, id="10ms"),
        pytest.param(0.005, 80, id="5ms"),
    ],
)
def test_free_fall_matches_semi_implicit_euler(
    time_step_s: float,
    steps: int,
    initial_velocity_z_m_s: float,
    simulation_device: str,
) -> None:
    # The decorators combine three initial velocities with two step sizes. The
    # non-zero cases catch a solver initialisation that accidentally drops v0.
    from brics.examples.free_fall import simulate_free_fall

    initial_height_m = 1.0
    gravity_z_m_s2 = -9.81
    samples = simulate_free_fall(
        initial_height_m=initial_height_m,
        initial_velocity_z_m_s=initial_velocity_z_m_s,
        gravity_z_m_s2=gravity_z_m_s2,
        time_step_s=time_step_s,
        steps=steps,
        device=simulation_device,
    )

    # Include the initial state, then one sample after each completed physics step.
    assert len(samples) == steps + 1
    for step, sample in enumerate(samples):
        time_s = step * time_step_s
        expected_velocity = initial_velocity_z_m_s + gravity_z_m_s2 * time_s

        continuous_height = (
            initial_height_m
            + initial_velocity_z_m_s * time_s
            + 0.5 * gravity_z_m_s2 * time_s**2
        )
        # Gravity is constant, so the exact displacement uses the mean velocity
        # during each step. Euler uses the end velocity, which differs from the
        # mean by g * dt / 2. Over time t the height difference is g * dt * t / 2.
        expected_height = (
            continuous_height + 0.5 * gravity_z_m_s2 * time_s * time_step_s
        )

        # Absolute tolerances also apply near zero. Allow float32 round-off over
        # 80 steps while resolving the millimetre-scale integration error.
        assert sample.time_s == pytest.approx(time_s, abs=1e-6, rel=0)
        assert sample.height_m == pytest.approx(expected_height, abs=1e-5, rel=0)
        assert sample.velocity_z_m_s == pytest.approx(
            expected_velocity, abs=1e-5, rel=0
        )


def test_free_fall_with_zero_steps_returns_initial_state(
    simulation_device: str,
) -> None:
    from brics.examples.free_fall import FreeFallSample, simulate_free_fall

    samples = simulate_free_fall(
        initial_height_m=2.5,
        initial_velocity_z_m_s=-1.5,
        gravity_z_m_s2=-9.81,
        time_step_s=0.01,
        steps=0,
        device=simulation_device,
    )

    # These initial values are exactly representable in float32. Exact equality
    # checks that setup preserved them and the function returned just one sample.
    assert samples == [FreeFallSample(time_s=0.0, height_m=2.5, velocity_z_m_s=-1.5)]


def test_free_fall_rejects_non_finite_solver_output(simulation_device: str) -> None:
    from brics.examples.free_fall import simulate_free_fall

    # This finite input passes validation but overflows float32 position updates.
    # The failure must reach the caller before an invalid trajectory is returned.
    with pytest.raises(RuntimeError, match="Non-finite free-fall state"):
        simulate_free_fall(
            initial_height_m=1.0,
            initial_velocity_z_m_s=0.0,
            gravity_z_m_s2=-9.81,
            time_step_s=1e20,
            steps=1,
            device=simulation_device,
        )
