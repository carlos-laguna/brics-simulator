"""Check invalid inputs on the host, before any simulation dependencies load."""

from typing import Literal

import pytest

from brics.examples.free_fall import simulate_free_fall


@pytest.mark.parametrize(
    "steps",
    [
        pytest.param(True, id="boolean"),
        pytest.param(1.5, id="fractional"),
        pytest.param("40", id="string"),
        pytest.param(None, id="missing"),
    ],
)
def test_free_fall_rejects_non_integer_steps(steps: object) -> None:
    # Python treats bool as an int subclass, so True needs its own regression case.
    # Passing the wrong type is deliberate here to exercise the runtime check.
    with pytest.raises(TypeError, match="steps must be an integer"):
        simulate_free_fall(
            initial_height_m=1.0,
            initial_velocity_z_m_s=0.0,
            gravity_z_m_s2=-9.81,
            time_step_s=0.01,
            steps=steps,  # type: ignore[arg-type]
        )


def test_free_fall_rejects_negative_steps() -> None:
    with pytest.raises(ValueError, match="steps must be non-negative"):
        simulate_free_fall(
            initial_height_m=1.0,
            initial_velocity_z_m_s=0.0,
            gravity_z_m_s2=-9.81,
            time_step_s=0.01,
            steps=-1,
        )


@pytest.mark.parametrize(
    "time_step_s",
    [
        pytest.param(0.0, id="zero"),
        pytest.param(-0.01, id="negative"),
        pytest.param(float("nan"), id="nan"),
        pytest.param(float("inf"), id="positive-infinity"),
        pytest.param(float("-inf"), id="negative-infinity"),
    ],
)
def test_free_fall_rejects_invalid_time_step(time_step_s: float) -> None:
    # NaN and infinity would otherwise propagate into the solver and its samples.
    with pytest.raises(ValueError, match="time_step_s must be finite and positive"):
        simulate_free_fall(
            initial_height_m=1.0,
            initial_velocity_z_m_s=0.0,
            gravity_z_m_s2=-9.81,
            time_step_s=time_step_s,
            steps=40,
        )


@pytest.mark.parametrize("field", ["height", "velocity", "gravity"])
@pytest.mark.parametrize(
    "value",
    [
        pytest.param(float("nan"), id="nan"),
        pytest.param(float("inf"), id="positive-infinity"),
        pytest.param(float("-inf"), id="negative-infinity"),
    ],
)
def test_free_fall_rejects_non_finite_physical_inputs(
    field: Literal["height", "velocity", "gravity"], value: float
) -> None:
    # The two decorators generate nine cases. Change one input at a time so a
    # validation check on another invalid input cannot hide a missing check.
    initial_state = {"height": 1.0, "velocity": 0.0, "gravity": -9.81}
    initial_state[field] = value
    with pytest.raises(
        ValueError, match="initial height, initial velocity and gravity must be finite"
    ):
        simulate_free_fall(
            initial_height_m=initial_state["height"],
            initial_velocity_z_m_s=initial_state["velocity"],
            gravity_z_m_s2=initial_state["gravity"],
            time_step_s=0.01,
            steps=40,
        )
