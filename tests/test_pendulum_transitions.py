"""Actual-engine slack, unloading and impulse references, declared before support.

Geometry has a 1 um uncertainty band; loading uses the unmodified native force.
The independent momentum budget is 2 um/s per interval and 1e-5 N s/kg per run.
Refinement compares equal 0.2 s durations: peak changes <=5%, event impulse <=2.5%,
total impulse <=0.5% of weight times duration. See the guide for rationale.
"""

from dataclasses import replace
from itertools import pairwise
from math import cos, sin, sqrt

import pytest

from brics.examples import pendulum
from brics.examples.pendulum import PendulumConfig, PendulumSample, simulate_pendulum


def _config(device: str, extension: float, speed: float) -> PendulumConfig:
    return PendulumConfig(
        device=device,
        initial_extension_m=extension,
        initial_radial_velocity_m_s=speed,
        initial_angle_rad=0,
        time_step_s=0.0005,
        steps=400,
    )


def _check_intervals(config: PendulumConfig, samples: list[PendulumSample]) -> None:
    impulse = [0.0, 0.0, 0.0]
    for previous, sample in pairwise(samples):
        assert sample.tension_n is not None and sample.tension_n >= 0
        assert sample.tension_time_s == previous.time_s
        assert sample.loading_state == (
            "loaded" if sample.tension_n > 0 else "unloaded"
        )
        if previous.line_length_m < config.nominal_length_m - 1e-6:
            assert sample.tension_n == 0
        for axis in range(3):
            line_impulse = (
                -previous.position_world_m[axis]
                / previous.line_length_m
                * sample.tension_n
                * config.time_step_s
            )
            impulse[axis] += line_impulse
            gravity = config.gravity_z_m_s2 if axis == 2 else 0.0
            assert sample.velocity_world_m_s[axis] - previous.velocity_world_m_s[
                axis
            ] == pytest.approx(
                line_impulse / config.mass_kg + gravity * config.time_step_s,
                abs=2e-6,
                rel=0,
            )
    duration = samples[-1].time_s
    for axis in range(3):
        net = config.mass_kg * (
            samples[-1].velocity_world_m_s[axis] - samples[0].velocity_world_m_s[axis]
        )
        gravity_impulse = (
            config.mass_kg * config.gravity_z_m_s2 * duration if axis == 2 else 0
        )
        assert net == pytest.approx(
            impulse[axis] + gravity_impulse, abs=1e-5 * config.mass_kg, rel=0
        )


@pytest.mark.parametrize("speed", [-0.08, 0.08], ids=["upward", "downward"])
@pytest.mark.parametrize("angle", [-0.05, 0.05])
def test_initially_slack_motion_matches_free_flight(
    simulation_device: str, speed: float, angle: float
) -> None:
    config = replace(
        _config(simulation_device, -0.01, speed), initial_angle_rad=angle, steps=40
    )
    samples = simulate_pendulum(config)
    initial = samples[0]
    assert initial.tension_n is None and initial.loading_state is None
    assert initial.geometry_state == "slack"
    assert initial.position_world_m == pytest.approx(
        (0.99 * sin(angle), 0, -0.99 * cos(angle)), abs=1e-7, rel=0
    )
    assert initial.velocity_world_m_s == pytest.approx(
        (speed * sin(angle), 0, -speed * cos(angle)), abs=1e-8, rel=0
    )
    for sample in samples:
        t, dt = sample.time_s, config.time_step_s
        expected_position = tuple(
            initial.position_world_m[a]
            + initial.velocity_world_m_s[a] * t
            + (0.5 * config.gravity_z_m_s2 * t * (t + dt) if a == 2 else 0)
            for a in range(3)
        )
        expected_velocity = tuple(
            initial.velocity_world_m_s[a] + (config.gravity_z_m_s2 * t if a == 2 else 0)
            for a in range(3)
        )
        assert sample.position_world_m == pytest.approx(
            expected_position, abs=2e-6, rel=0
        )
        assert sample.velocity_world_m_s == pytest.approx(
            expected_velocity, abs=2e-6, rel=0
        )
        assert sample.geometry_state == "slack"
        if sample.step_index:
            assert sample.tension_n == 0
    _check_intervals(config, samples)


@pytest.mark.parametrize("extension", [-1e-5, -5e-7, 0, 5e-7, 1e-5])
@pytest.mark.parametrize("angle", [0, 0.05])
def test_nominal_activation_boundary_retains_geometry_and_force(
    simulation_device: str, extension: float, angle: float
) -> None:
    config = replace(
        _config(simulation_device, extension, 0), initial_angle_rad=angle, steps=4
    )
    samples = simulate_pendulum(config)
    assert samples[0].geometry_state == (
        "slack" if extension < -1e-6 else "extended" if extension > 1e-6 else "boundary"
    )
    assert samples[0].loading_state is None
    if extension < -1e-6:
        assert samples[1].tension_n == 0
    elif extension > 1e-6:
        assert samples[1].tension_n > 0
    # Within the band, native activation may differ between devices. Every
    # reported force must still explain the actual interval momentum change.
    _check_intervals(config, samples)


def _sequence(samples: list[PendulumSample]) -> list[str]:
    values = [s.loading_state for s in samples if s.loading_state is not None]
    return [value for i, value in enumerate(values) if not i or value != values[i - 1]]


def test_loaded_payload_unloads_then_retensions_with_separate_timing(
    simulation_device: str,
) -> None:
    config = _config(simulation_device, 0.0004, -0.08)
    samples = simulate_pendulum(config)
    assert samples[1].tension_n > 0
    assert _sequence(samples) == ["loaded", "unloaded", "loaded"]
    assert any(s.geometry_state == "slack" for s in samples)
    # Force describes an earlier stage, not the geometry in this same row.
    assert any(
        s.geometry_state == "slack" and s.loading_state == "loaded" for s in samples
    )
    changes = [
        (a, b) for a, b in pairwise(samples[1:]) if a.loading_state != b.loading_state
    ]
    for a, b in changes:
        assert b.tension_time_s - a.tension_time_s == pytest.approx(
            config.time_step_s, abs=1e-15
        )
    _check_intervals(config, samples)


@pytest.mark.parametrize("speed", [-0.08, 0, 0.08])
def test_first_loading_brackets_discrete_ballistic_crossing(
    simulation_device: str, speed: float
) -> None:
    config = replace(_config(simulation_device, -0.01, speed), steps=200)
    samples = simulate_pendulum(config)
    first = next(s for s in samples[1:] if s.tension_n > 0)
    t, dt = first.tension_time_s, config.time_step_s
    radius = samples[0].line_length_m
    radial_speed = -samples[0].velocity_world_m_s[2]

    def free_radius(time_s: float) -> float:
        return radius + radial_speed * time_s + 0.5 * 9.81 * time_s * (time_s + dt)

    # First force is evaluated at the first definitely extended input stage,
    # allowing the 1 um geometry band, never at the returned endpoint time.
    assert free_radius(t - dt) <= 1 + 1e-6
    assert free_radius(t) >= 1 - 1e-6
    for sample in samples[: first.step_index]:
        assert sample.line_length_m == pytest.approx(
            free_radius(sample.time_s), abs=2e-6, rel=0
        )
    _check_intervals(config, samples)


def _metrics(
    config: PendulumConfig, samples: list[PendulumSample]
) -> tuple[float, float, float]:
    speed, extension = config.initial_radial_velocity_m_s, config.initial_extension_m
    crossing = (
        (-speed + sqrt(speed**2 - 2 * 9.81 * extension)) / 9.81
        if extension < 0
        else 0.0
    )
    forces = [s.tension_n for s in samples[1:]]
    assert all(force is not None for force in forces)
    event = sum(
        s.tension_n
        * max(0, min(s.time_s, crossing + 0.1) - max(s.tension_time_s, crossing))
        for s in samples[1:]
    )
    return max(forces), sum(forces) * config.time_step_s, event


@pytest.mark.parametrize(
    "extension,speed", [(-0.01, -0.08), (-0.01, 0.08), (0.0004, -0.08)]
)
def test_retension_peak_and_impulse_are_resolved_over_equal_durations(
    simulation_device: str, extension: float, speed: float
) -> None:
    results = []
    for dt in (0.0005, 0.00025):
        config = replace(
            _config(simulation_device, extension, speed),
            time_step_s=dt,
            steps=round(0.2 / dt),
        )
        samples = simulate_pendulum(config)
        _check_intervals(config, samples)
        results.append(_metrics(config, samples))
    coarse, fine = results
    assert abs(coarse[0] / fine[0] - 1) <= 0.05
    assert abs(coarse[1] - fine[1]) <= 0.005 * 9.81 * 0.2
    assert abs(coarse[2] / fine[2] - 1) <= 0.025
    print(
        f"{simulation_device}: extension={extension}, speed={speed}, peak/total/event={results}"
    )


@pytest.mark.parametrize("extension,speed", [(-0.01, 0.08), (0.0004, -0.08)])
def test_numerical_regularisation_sensitivity_is_bounded(
    simulation_device: str,
    monkeypatch: pytest.MonkeyPatch,
    extension: float,
    speed: float,
) -> None:
    config = _config(simulation_device, extension, speed)
    baseline = simulate_pendulum(config)
    reference = _metrics(config, baseline)
    for solref in ((0.016, 1), (0.024, 1), (0.02, 0.8), (0.02, 1.2)):
        # Vary the actual engine's documented numerical parameters, not its
        # dynamics or force outputs. These are diagnostic settings, not API knobs.
        monkeypatch.setattr(pendulum, "_SOLREF", solref)
        samples = simulate_pendulum(config)
        _check_intervals(config, samples)
        measured = _metrics(config, samples)
        assert _sequence(samples) == _sequence(baseline)
        assert abs(measured[0] / reference[0] - 1) <= 0.30
        assert abs(measured[1] - reference[1]) <= 0.005 * 9.81 * 0.2
        assert abs(measured[2] / reference[2] - 1) <= 0.05
        print(
            f"{simulation_device}: solref={solref}, extension={extension}, peak/total/event={measured}"
        )


@pytest.mark.parametrize("mass,angle,speed", [(0.5, -0.05, -0.08), (2, 0.05, 0.08)])
def test_transition_mass_and_angle_corners_obey_vector_impulse_balance(
    simulation_device: str, mass: float, angle: float, speed: float
) -> None:
    config = replace(
        _config(simulation_device, -0.01, speed), mass_kg=mass, initial_angle_rad=angle
    )
    samples = simulate_pendulum(config)
    assert _sequence(samples) == ["unloaded", "loaded"]
    _check_intervals(config, samples)
