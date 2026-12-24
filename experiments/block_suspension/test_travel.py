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
