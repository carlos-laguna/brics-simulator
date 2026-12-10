"""Force-law and engine reference checks for the exploratory unilateral spring."""

import os

import pytest

from experiments.suspension_solver.spring_candidate import (
    UnilateralSpring,
    unilateral_tension_n,
)


@pytest.mark.parametrize(
    ("length_m", "radial_speed_m_s", "expected_n"),
    [
        pytest.param(0.8, -1.0, 0.0, id="slack-closing"),
        pytest.param(0.8, 1.0, 0.0, id="slack-opening"),
        pytest.param(1.0, 1.0, 0.0, id="boundary-opening"),
        pytest.param(1.001, -1.0, 0.0, id="no-compression"),
        pytest.param(1.001, 1.0, 120.0, id="elastic-plus-viscous"),
        pytest.param(1.0 + 9.81 / 20000.0, 0.0, 9.81, id="static-balance"),
    ],
)
def test_tension_law(
    length_m: float, radial_speed_m_s: float, expected_n: float
) -> None:
    assert unilateral_tension_n(
        length_m, radial_speed_m_s, 1.0, 20000.0, 100.0
    ) == pytest.approx(expected_n, abs=1e-10)


@pytest.mark.parametrize(
    "device",
    [
        pytest.param(
            "cpu",
            marks=[
                pytest.mark.cpu,
                pytest.mark.skipif(
                    os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
                    reason="Set BRICS_RUN_CPU_TESTS=1 to exercise the engine",
                ),
            ],
            id="cpu",
        ),
        pytest.param(
            "cuda:0",
            marks=[
                pytest.mark.gpu,
                pytest.mark.skipif(
                    os.environ.get("BRICS_RUN_GPU_TESTS") != "1",
                    reason="Set BRICS_RUN_GPU_TESTS=1 to exercise the engine",
                ),
            ],
            id="gpu",
        ),
    ],
)
@pytest.mark.parametrize(
    ("height_m", "speed_m_s", "expected_force_n"),
    [
        pytest.param(-0.8, 1.0, 0.0, id="slack-upward"),
        pytest.param(-0.8, -1.0, 0.0, id="slack-downward"),
        pytest.param(-1.001, 1.0, 0.0, id="stretched-unloading"),
        pytest.param(-(1.0 + 9.81 / 20000.0), 0.0, 9.81, id="equilibrium"),
    ],
)
def test_engine_applies_tension_at_step_input(
    device: str, height_m: float, speed_m_s: float, expected_force_n: float
) -> None:
    candidate = UnilateralSpring(
        device=device,
        position_world_m=(0.0, 0.0, height_m),
        velocity_world_m_s=(0.0, 0.0, speed_m_s),
    )
    assert candidate.observe()["line_force_n"] is None
    candidate.step(0.001)
    sample = candidate.observe()
    # Force storage and application are independently checked: changing the
    # reported number alone cannot pass the momentum-balance assertion.
    assert sample["line_force_n"] == pytest.approx(expected_force_n, abs=0.002)
    expected_velocity = speed_m_s + (expected_force_n - 9.81) * 0.001
    assert sample["velocity_world_m_s"][2] == pytest.approx(expected_velocity, abs=3e-6)
    assert candidate.metadata()["mass_kg"] == pytest.approx(1.0)


def test_zero_length_is_slack_without_a_direction() -> None:
    assert unilateral_tension_n(0.0, 1.0, 1.0, 20000.0, 100.0) == 0.0
