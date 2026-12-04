"""GPU reference cases for a body falling under constant gravity without contact."""

import pytest


@pytest.mark.gpu
@pytest.mark.parametrize(
    ("time_step_s", "steps"),
    [
        # Each row runs the same test for 0.40 s. The ID labels one step in ms.
        pytest.param(0.01, 40, id="10ms"),
        pytest.param(0.005, 80, id="5ms"),
    ],
)
def test_free_fall_matches_semi_implicit_euler(time_step_s: float, steps: int) -> None:
    # Import at execution time so CPU-only environments can collect and deselect this test.
    from brics.examples.free_fall import simulate_free_fall

    initial_height_m = 1.0
    initial_velocity_z_m_s = 0.0  # Released from rest.
    gravity_z_m_s2 = -9.81
    samples = simulate_free_fall(
        initial_height_m=initial_height_m,
        initial_velocity_z_m_s=initial_velocity_z_m_s,
        gravity_z_m_s2=gravity_z_m_s2,
        time_step_s=time_step_s,
        steps=steps,
        device="cuda:0",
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
