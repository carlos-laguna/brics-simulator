"""Actual-engine references; tolerances are declared before running the scene.

Static: 2 micrometres in position, 0.1% of weight in tension and 0.1 mm/s
settled speed. These resolve the ~0.37 mm numerical compliance and allow
float32 state transfer. Swing: 0.01% period error after finite-amplitude and
static-compliance corrections, shrinking timestep differences with a 2 us
round-off floor. Runs compare equal physical durations, not step counts.
"""

from itertools import pairwise
from math import atan2, cos, dist, pi, sin, sqrt
from statistics import mean

import pytest

from brics.examples.pendulum import PendulumConfig, PendulumSample, simulate_pendulum


def _static_extension_m(gravity_m_s2: float) -> float:
    # Independent solution of MuJoCo's scalar equilibrium equation, not a
    # measurement fitted to the engine or the implementation's initial state.
    lower, upper = 0.0, 0.001
    for _ in range(60):
        extension = (lower + upper) / 2
        x = extension / 0.001
        sigmoid = 2 * x * x if x < 0.5 else 1 - 2 * (1 - x) ** 2
        impedance = 0.9 + 0.05 * sigmoid
        restoring = impedance**2 * extension / (0.95 * 0.02) ** 2
        if restoring > (1 - impedance) * gravity_m_s2:
            upper = extension
        else:
            lower = extension
    return (lower + upper) / 2


def _period_s(samples: list[PendulumSample]) -> float:
    crossings = []
    for left, right in pairwise(samples):
        x0, x1 = left.position_world_m[0], right.position_world_m[0]
        if x0 > 0 >= x1:
            crossings.append(
                left.time_s + (right.time_s - left.time_s) * x0 / (x0 - x1)
            )
    assert len(crossings) >= 2
    return mean(b - a for a, b in pairwise(crossings))


@pytest.mark.parametrize(
    "mass_kg,length_m,gravity", [(1.0, 1.0, 9.81), (0.5, 0.5, 1.0), (2.0, 2.0, 20.0)]
)
def test_static_hang_matches_compliance_and_weight(
    simulation_device: str, mass_kg: float, length_m: float, gravity: float
) -> None:
    samples = simulate_pendulum(
        PendulumConfig(
            mass_kg=mass_kg,
            nominal_length_m=length_m,
            gravity_z_m_s2=-gravity,
            initial_angle_rad=0,
            steps=1000,
            device=simulation_device,
        )
    )
    expected_length = length_m + _static_extension_m(gravity)
    for sample in samples[750:]:
        assert sample.position_world_m == pytest.approx(
            (0, 0, -expected_length), abs=2e-6, rel=0
        )
        assert sample.line_length_m == pytest.approx(expected_length, abs=2e-6, rel=0)
        assert sample.tension_n == pytest.approx(mass_kg * gravity, rel=0.001)
        assert dist(sample.velocity_world_m_s, (0, 0, 0)) < 1e-4


@pytest.mark.parametrize("angle", [-0.05, 0.05])
def test_initial_sample_is_preloaded_at_rest_in_world_frame(
    simulation_device: str, angle: float
) -> None:
    (sample,) = simulate_pendulum(
        PendulumConfig(initial_angle_rad=angle, steps=0, device=simulation_device)
    )
    assert sample.step_index == 0
    assert sample.time_s == 0
    assert sample.tension_n is None
    assert sample.tension_time_s is None
    # Preload is a declared initial extension, not a fabricated force reading.
    assert sample.position_world_m == pytest.approx(
        (1.0004 * sin(angle), 0, -1.0004 * cos(angle)), abs=1e-7, rel=0
    )
    assert sample.velocity_world_m_s == (0, 0, 0)
    assert sample.rotation_world_wxyz == (1, 0, 0, 0)
    assert sample.angular_velocity_world_rad_s == (0, 0, 0)


def test_small_swing_period_refines_towards_compliant_reference(
    simulation_device: str,
) -> None:
    periods = []
    for dt in (0.004, 0.002, 0.001):
        samples = simulate_pendulum(
            PendulumConfig(
                time_step_s=dt, steps=round(6 / dt), device=simulation_device
            )
        )
        assert len(samples) == round(6 / dt) + 1
        for index, sample in enumerate(samples):
            assert sample.step_index == index
            assert sample.time_s == index * dt
            assert sample.position_world_m[1] == pytest.approx(0, abs=1e-7)
            assert sample.rotation_world_wxyz == pytest.approx((1, 0, 0, 0), abs=1e-7)
            assert sample.angular_velocity_world_rad_s == pytest.approx(
                (0, 0, 0), abs=1e-7
            )
            assert sample.line_length_m > 1
            assert (
                abs(atan2(sample.position_world_m[0], -sample.position_world_m[2]))
                <= 0.05001
            )
            if index:
                assert sample.tension_time_s == (index - 1) * dt
                assert sample.tension_n is not None and sample.tension_n > 0
        periods.append(_period_s(samples))
    reference = (
        2
        * pi
        * sqrt((1 + _static_extension_m(9.81)) / 9.81)
        * (1 + 0.05**2 / 16 + 11 * 0.05**4 / 3072)
    )
    assert all(abs(period / reference - 1) < 1e-4 for period in periods)
    assert abs(periods[2] - periods[1]) < 0.6 * abs(periods[1] - periods[0]) + 2e-6
    assert abs(periods[2] - periods[1]) < 1e-5
    print(
        f"{simulation_device}: periods_s={periods}, corrected_reference_s={reference}"
    )


def test_tension_matches_interval_momentum_balance(simulation_device: str) -> None:
    dt, mass, gravity = 0.002, 1.7, 9.81
    samples = simulate_pendulum(
        PendulumConfig(mass_kg=mass, steps=250, device=simulation_device)
    )
    for previous, sample in pairwise(samples):
        assert sample.tension_n is not None
        for axis in range(3):
            direction = -previous.position_world_m[axis] / previous.line_length_m
            expected = (
                sample.tension_n * direction / mass - (gravity if axis == 2 else 0)
            ) * dt
            observed = (
                sample.velocity_world_m_s[axis] - previous.velocity_world_m_s[axis]
            )
            # Float32 velocity round-off and GPU solver residual; 2e-6 m/s
            # resolves the preload transient and distinguishes endpoint force.
            assert observed == pytest.approx(expected, abs=2e-6, rel=0)


@pytest.mark.parametrize(
    "mass_kg,length_m,gravity,dt", [(2.0, 0.5, 20.0, 0.004), (0.5, 2.0, 1.0, 0.001)]
)
def test_envelope_corners_remain_taut_and_follow_small_swing(
    simulation_device: str, mass_kg: float, length_m: float, gravity: float, dt: float
) -> None:
    # Fastest and slowest natural frequency, both mass extremes and the negative
    # release direction. A cosine with corrected frequency neglects O(angle^3)
    # waveform terms (<1e-6 rad here). Allow half-step phase error plus 1e-5 rad
    # for that approximation and radial compliance during the preload transient.
    angle = -0.05
    radius = length_m + _static_extension_m(gravity)
    omega = sqrt(gravity / radius) / (1 + angle**2 / 16 + 11 * angle**4 / 3072)
    samples = simulate_pendulum(
        PendulumConfig(
            mass_kg=mass_kg,
            nominal_length_m=length_m,
            gravity_z_m_s2=-gravity,
            initial_angle_rad=angle,
            time_step_s=dt,
            steps=round(6 / dt),
            device=simulation_device,
        )
    )
    for sample in samples:
        measured = atan2(sample.position_world_m[0], -sample.position_world_m[2])
        assert measured == pytest.approx(
            angle * cos(omega * sample.time_s),
            abs=0.6 * abs(angle) * omega * dt + 1e-5,
            rel=0,
        )
        assert sample.line_length_m > length_m
        if sample.step_index:
            assert sample.tension_n is not None and sample.tension_n > 0
