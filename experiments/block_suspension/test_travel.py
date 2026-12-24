"""Check the two driven slides and the free block on native CPU."""

import os
from typing import Any

import pytest

pytestmark = [
    pytest.mark.cpu,
    pytest.mark.skipif(
        os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
        reason="Set BRICS_RUN_CPU_TESTS=1 to run support travel on CPU",
    ),
]


def test_held_support_carries_two_weights() -> None:
    from .travel import run

    trace = run("hold")
    assert len(trace) == 4251
    first = trace[0]
    assert first.support_m == pytest.approx((0.43, 0, 1.75))
    assert first.block.position_m == pytest.approx((0.43, 0, 0.7996))
    assert first.input_m_s is first.effort_n is None
    assert first.block.tension_n is None
    for s in trace[125:]:
        assert s.input_m_s == (0, 0)
        assert s.effort_n == pytest.approx((0, 235.44), abs=0.23544)
        assert s.block.tension_n == pytest.approx(117.72, rel=0.001)
        assert s.block.span_m == pytest.approx(0.750564221, abs=5e-6)
        assert s.support_m == pytest.approx((0.43, 0, 1.75), abs=5e-6)
        assert max(map(abs, s.velocity_m_s + s.block.velocity_m_s)) < 1e-4


@pytest.mark.parametrize(
    "field,index,value,reason",
    [
        ("jnt_axis", (0, 0), -1, "axes"),
        ("jnt_range", (1, 0), -0.1, "travel"),
        ("site_pos", (0, 0), 0.001, "local pins"),
        ("tendon_range", (0, 0), 0.1, "line range"),
        ("actuator_forcerange", (1, 1), 220, "effort"),
        ("actuator_trnid", (1, 0), 0, "transmission"),
    ],
)
def test_wrong_compilation_aborts_before_stepping(
    monkeypatch: pytest.MonkeyPatch,
    field: str,
    index: tuple[int, int],
    value: float,
    reason: str,
) -> None:
    import newton

    from .travel import run

    original = newton.solvers.SolverMuJoCo

    def corrupt(*args: object, **kwargs: object) -> Any:
        solver = original(*args, **kwargs)
        getattr(solver.mj_model, field)[index] = value
        monkeypatch.setattr(solver, "step", lambda *args: pytest.fail("stepped"))
        return solver

    monkeypatch.setattr(newton.solvers, "SolverMuJoCo", corrupt)
    with pytest.raises(ValueError, match=reason):
        run("hold")


@pytest.mark.parametrize("refined", [False, True])
def test_drive_tracks_the_request_and_reaches_the_design_height(refined: bool) -> None:
    import numpy as np

    from .travel import run

    trace = run("travel", refined=refined)
    dt = 0.001 if refined else 0.002
    t = np.arange(round(8.5 / dt) + 1) * dt
    np.testing.assert_array_equal([s.block.time_s for s in trace], t)

    # Integrate the native inputs on their own clock. Compare every boundary
    # to an independently evaluated displacement, including the plateau.
    clock = np.arange(4251) / 500

    def rise(start: float, duration: float) -> Any:
        u = np.clip((clock - start) / duration, 0, 1)
        return 6 * u**5 - 15 * u**4 + 10 * u**3

    x = 0.015 * (rise(0.5, 1) + rise(0.934, 1) - rise(2.522, 1) - rise(2.956, 1))
    z = -0.5 * rise(4.5, 3)
    target = np.column_stack((x, z))
    command = np.array([s.input_m_s for s in trace[1:]], dtype=float)
    expected = np.repeat(np.diff(target, axis=0) * 500, 2 if refined else 1, axis=0)
    np.testing.assert_allclose(command, expected, atol=2e-8, rtol=0)
    demand = np.cumsum(command * dt, axis=0)
    actual = np.array([s.support_m for s in trace[1:]])[:, [0, 2]] - [0.43, 1.75]
    assert np.all(np.abs(actual - demand) < [0.001, 0.004])
    assert max(actual[:, 0]) == pytest.approx(0.03, abs=0.001)
    assert abs(actual[round(4.5 / dt) - 1, 0]) < 0.001
    assert actual[-1, 1] == pytest.approx(-0.5, abs=0.0001)
    velocity = np.array([s.velocity_m_s for s in trace[:-1]])[:, [0, 2]]
    assert np.max(abs(velocity[t[:-1] >= 0.25] - command[t[:-1] >= 0.25])) < 0.005
    effort = np.array([s.effort_n for s in trace[1:]], dtype=float)
    np.testing.assert_allclose(
        effort, [0, 235.44] + 3600 * (command - velocity), atol=0.001, rtol=0
    )
    assert np.all(abs(effort) < [40, 300])
    assert max(effort[t[:-1] > 6, 1]) > 240

    centre = np.array([s.block.position_m for s in trace])
    assert max(abs(centre[1:, 0] - 0.43 - actual[:, 0])) > 0.002
    assert min(centre[:, 2]) < 0.300
    settled = centre[t >= 8]
    assert np.max(abs(settled - [0.43, 0, 0.300])) < 0.001
    assert np.ptp(settled[:, 2]) < 20e-6
    assert centre[round(0.5 / dt), 2] - centre[-1, 2] == pytest.approx(
        0.500, abs=0.0001
    )


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("disconnect", "input"),
        ("missing", "line limit"),
        ("nan", "force"),
        ("saturate", "effort"),
        ("lost", "transmitted"),
    ],
)
def test_missing_or_disconnected_drive_evidence_stops_the_run(
    monkeypatch: pytest.MonkeyPatch, fault: str, reason: str
) -> None:
    import newton

    from .travel import run

    step = newton.solvers.SolverMuJoCo.step

    def corrupt(
        solver: Any, before: Any, after: Any, control: Any, contacts: Any, dt: float
    ) -> None:
        if fault == "disconnect":
            control.mujoco.ctrl.zero_()
        if fault == "saturate":
            solver.mj_model.actuator_forcerange[1, 1] = 220
        step(solver, before, after, control, contacts, dt)
        data = solver.mj_data
        if fault == "missing":
            data.nefc = 0
        if fault == "nan":
            data.actuator_force[1] = float("nan")
        if fault == "lost":
            data.qfrc_actuator[1] = 0

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", corrupt)
    with pytest.raises(ValueError, match=reason):
        run("travel")
