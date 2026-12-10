"""Public configurations accept real scalars that can be recorded consistently."""

import json
from dataclasses import asdict
from fractions import Fraction

import pytest

from brics.determinism import DeterminismProbeConfig
from brics.examples.free_fall import FreeFallConfig, simulate_free_fall
from brics.examples.pendulum import PendulumConfig

_CASES = [
    (FreeFallConfig, "initial_height_m", Fraction(1)),
    (FreeFallConfig, "initial_velocity_z_m_s", Fraction(0)),
    (FreeFallConfig, "gravity_z_m_s2", Fraction(-981, 100)),
    (FreeFallConfig, "time_step_s", Fraction(1, 100)),
    (PendulumConfig, "nominal_length_m", Fraction(1)),
    (PendulumConfig, "mass_kg", Fraction(1)),
    (PendulumConfig, "initial_angle_rad", Fraction(1, 20)),
    (PendulumConfig, "gravity_z_m_s2", Fraction(-981, 100)),
    (PendulumConfig, "time_step_s", Fraction(1, 500)),
    (PendulumConfig, "initial_extension_m", Fraction(1, 2500)),
    (PendulumConfig, "initial_radial_velocity_m_s", Fraction(0)),
    (DeterminismProbeConfig, "time_step_s", Fraction(1, 100)),
    (DeterminismProbeConfig, "tolerance", Fraction(0)),
]


@pytest.mark.parametrize("config_type,field,value", _CASES)
def test_accepted_real_scalars_can_be_serialised_as_json_numbers(
    config_type: type[FreeFallConfig | PendulumConfig | DeterminismProbeConfig],
    field: str,
    value: Fraction,
) -> None:
    config = config_type(**{field: value})  # type: ignore[arg-type]
    recorded = json.loads(json.dumps(asdict(config), allow_nan=False))
    assert recorded[field] == float(value)


@pytest.mark.parametrize("config_type,field,value", _CASES)
def test_booleans_cannot_supply_physical_values_or_tolerances(
    config_type: type[FreeFallConfig | PendulumConfig | DeterminismProbeConfig],
    field: str,
    value: Fraction,
) -> None:
    with pytest.raises(TypeError, match=field):
        config_type(**{field: True})  # type: ignore[arg-type]


def test_real_scalar_inputs_reach_the_free_fall_integrator(
    simulation_device: str,
) -> None:
    samples = simulate_free_fall(
        initial_height_m=Fraction(1),  # type: ignore[arg-type]
        initial_velocity_z_m_s=Fraction(0),  # type: ignore[arg-type]
        gravity_z_m_s2=Fraction(-981, 100),  # type: ignore[arg-type]
        time_step_s=Fraction(1, 100),  # type: ignore[arg-type]
        steps=2,
        device=simulation_device,
    )
    # Semi-implicit Euler: z_n = z_0 + n*dt*v_0 + g*dt²*n*(n+1)/2.
    assert samples[-1].height_m == pytest.approx(1 - 9.81 * 0.01**2 * 3, abs=2e-7)
    assert samples[-1].velocity_z_m_s == pytest.approx(-9.81 * 0.02, abs=2e-7)
    assert samples[-1].time_s == 0.02
