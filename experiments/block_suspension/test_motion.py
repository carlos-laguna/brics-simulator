"""Independent measurements of the rotating block on the locked CPU stack."""

import os
from math import sqrt

import pytest

from . import run

pytestmark = [
    pytest.mark.cpu,
    pytest.mark.skipif(
        os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
        reason="Set BRICS_RUN_CPU_TESTS=1 to run the suspension on CPU",
    ),
]


@pytest.mark.parametrize("refined", [False, True])
def test_hang_settles_at_weight_with_numerical_extension(refined: bool) -> None:
    samples = run("hang", refined=refined)
    assert len(samples) == (1001 if refined else 501)
    first = samples[0]
    assert first.time_s == 0 and first.tension_n is None
    assert first.position_m == pytest.approx((0.43, 0, 0.7996), abs=1e-7)
    assert first.rotation_wxyz == pytest.approx((sqrt(0.5), 0, 0, sqrt(0.5)))
    assert first.velocity_m_s == first.omega_rad_s == (0, 0, 0)
    assert first.span_m == pytest.approx(0.7504, abs=1e-7)
    assert samples[1].tension_n is not None and samples[1].tension_n > 118
    assert samples[-1].time_s == 1.0
    for sample in samples[1:]:
        assert sample.tension_n is not None and sample.tension_n > 0
        assert sample.position_m[:2] == pytest.approx((0.43, 0), abs=5e-6)
        assert sample.rotation_wxyz == pytest.approx(first.rotation_wxyz, abs=5e-6)
        if sample.time_s >= 0.75:
            assert sample.tension_n == pytest.approx(117.72, rel=0.001)
            assert sample.span_m == pytest.approx(0.750367182, abs=2e-6)
            assert abs(sample.velocity_m_s[2]) < 1e-4
            assert abs(sample.position_m[2] - samples[-1].position_m[2]) < 2e-6


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("slip", "local pins"),
        ("disabled", "upper limit"),
        ("lower", "range"),
        ("locked", "free joint"),
        ("inertia", "inertia"),
    ],
)
def test_faulty_compilation_stops_before_motion(
    monkeypatch: pytest.MonkeyPatch, fault: str, reason: str
) -> None:
    import mujoco
    import newton

    original = newton.solvers.SolverMuJoCo

    def corrupt(*args: object, **kwargs: object) -> object:
        solver = original(*args, **kwargs)
        model = solver.mj_model
        if fault == "slip":
            model.site_pos[model.wrap_objid[1], 0] += 0.001
        elif fault == "disabled":
            model.tendon_limited[0] = False
        elif fault == "lower":
            model.tendon_range[0, 0] = 0.1
        elif fault == "locked":
            model.jnt_type[0] = mujoco.mjtJoint.mjJNT_SLIDE
        else:
            model.body_inertia[1, 0] += 0.01
        monkeypatch.setattr(solver, "step", lambda *args: pytest.fail("stepped"))
        return solver

    monkeypatch.setattr(newton.solvers, "SolverMuJoCo", corrupt)
    with pytest.raises(ValueError, match=reason):
        run("hang")
