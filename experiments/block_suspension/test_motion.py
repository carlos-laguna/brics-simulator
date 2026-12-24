"""Independent measurements of the rotating block on the locked CPU stack."""

import os
from math import asin, dist, hypot, sqrt
from typing import Any

import pytest

from . import Sample, run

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
            assert hypot(*sample.velocity_m_s) < 1e-4
            assert hypot(*sample.omega_rad_s) < 1e-4
            assert abs(sample.position_m[2] - samples[-1].position_m[2]) < 2e-6


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("slip", "local pins"),
        ("disabled", "upper limit"),
        ("inactive", "line limit"),
        ("margin", "passive line"),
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
        elif fault == "inactive":
            model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_LIMIT)
        elif fault == "margin":
            model.tendon_margin[0] = 4e-6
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


def test_swing_excites_both_modes_of_the_box() -> None:
    import numpy as np

    # θ is line angle towards +X. Pitch φ is about world Y (body X at reset).
    # x'' = −gθ, φ'' = −k(θ+φ), x = lθ − aφ, to first order.
    g, length, a, angle = 9.81, 0.750367182, 0.20, 0.03
    k = 12 * g * a / 0.6084
    total = g / length + k * (1 + a / length)
    gap = sqrt(total**2 - 4 * g * k / length)
    low, high = (total - gap) / 2, (total + gap) / 2
    for refined in (False, True):
        trace = run("swing", refined=refined)
        assert trace[0].velocity_m_s == trace[0].omega_rad_s == (0, 0, 0)
        assert trace[-1].time_s == 0.8
        t = np.array([s.time_s for s in trace])
        slow = np.cos(sqrt(low) * t)
        beat = np.cos(sqrt(high) * t) - slow
        x = length * angle * slow + angle * (g - low * length) * beat / gap
        pitch = k * angle * beat / gap
        q = np.array([s.rotation_wxyz for s in trace])
        actual = np.arcsin(2 * (q[:, 1] * q[:, 3] + q[:, 0] * q[:, 2]))
        np.testing.assert_allclose(actual, pitch, atol=0.001, rtol=0)
        np.testing.assert_allclose(
            [s.position_m[0] for s in trace], 0.43 + x, atol=0.0005, rtol=0
        )
        assert min(actual) < -0.02 and trace[-1].position_m[0] < 0.43


def _forces(trace: list[Sample]) -> list[float]:
    forces = []
    assert trace[0].tension_n is None
    for sample in trace[1:]:
        assert sample.tension_n is not None and sample.tension_n >= 0
        forces.append(sample.tension_n)
    return forces


def test_unloading_free_flight_and_reloading_at_the_input_span() -> None:
    changes = []
    peaks = []
    impulses = []
    for refined in (False, True):
        trace = run("unload", refined=refined)
        dt = trace[1].time_s
        assert trace[-1].time_s == 0.2
        assert trace[0].velocity_m_s == pytest.approx((0, 0, 0.08))
        forces = _forces(trace)
        start = forces.index(0.0)
        end = next(i for i in range(start, len(forces)) if forces[i] > 0)
        assert start > 0 and min(forces[end:]) > 0
        assert min(s.span_m for s in trace[start:end]) < 0.75 - 1e-6
        changes.append((start * dt, end * dt))
        peaks.append(max(forces[end:]))
        impulses.append(sum(forces[: round(0.1 / dt)]) * dt)
        # Zero force on [start, end). Include the reloading input in flight.
        first = trace[start]
        v = first.velocity_m_s[2]
        for s in trace[start : end + 1]:
            t = s.time_s - first.time_s
            z = first.position_m[2] + v * t - 4.905 * t * (t + dt)
            assert s.position_m[2] == pytest.approx(z, abs=2e-6)
            assert s.velocity_m_s[2] == pytest.approx(v - 9.81 * t, abs=2e-6)
        assert trace[end - 1].span_m <= 0.75 + 1e-6
        assert trace[end].span_m >= 0.75 - 1e-6
    assert changes[0] == pytest.approx(changes[1], abs=0.0005 + 1e-15)
    assert peaks[0] == pytest.approx(peaks[1], rel=0.05)
    assert impulses[0] == pytest.approx(impulses[1], rel=0.025)


def _check_impulses(trace: list[Sample]) -> None:
    """Check world momentum at every endpoint against the prior input forces."""
    import mujoco
    import numpy as np

    dt = trace[1].time_s
    rotations = np.empty((len(trace), 3, 3))
    for s, rotation in zip(trace, rotations, strict=True):
        q = np.array(s.rotation_wxyz)
        assert np.linalg.norm(q) == pytest.approx(1, abs=1e-6)
        mujoco.mju_quat2Mat(rotation.ravel(), q / np.linalg.norm(q))
    lever = rotations @ [0, 0, 0.2]
    line = [0.43, 0, 1.75] - (np.array([s.position_m for s in trace]) + lever)
    span = np.linalg.norm(line, axis=1)
    np.testing.assert_allclose(span, [s.span_m for s in trace], atol=1e-6, rtol=0)
    tension = np.array(_forces(trace))
    assert np.all(tension[span[:-1] < 0.75 - 1e-6] == 0)
    pull = line[:-1] * (dt * tension / span[:-1])[:, None]

    p = 12 * np.array([s.velocity_m_s for s in trace])
    inertia = (
        rotations @ np.diag([0.6084, 0.3204, 0.7488]) @ rotations.transpose(0, 2, 1)
    )
    h = np.einsum("nij,nj->ni", inertia, [s.omega_rad_s for s in trace])
    for momentum, impulse, local, total in (
        (p, pull + [0, 0, -117.72 * dt], 24e-6, 120e-6),
        (h, np.cross(lever[:-1], pull), 2e-6, 10e-6),
    ):
        np.testing.assert_allclose(
            np.diff(momentum, axis=0), impulse, rtol=0, atol=local
        )
        np.testing.assert_allclose(
            momentum[-1] - momentum[0], impulse.sum(axis=0), rtol=0, atol=total
        )


@pytest.mark.parametrize("case", ["hang", "swing", "unload"])
def test_line_impulses_and_refinement(case: str) -> None:
    import numpy as np

    coarse = run(case)
    fine = run(case, refined=True)
    for samples in [coarse, fine]:
        _check_impulses(samples)
    duration = coarse[-1].time_s
    dt = 0.0005 if case == "unload" else 0.002
    assert sum(_forces(coarse)) * dt == pytest.approx(
        sum(_forces(fine)) * dt / 2, abs=0.005 * 117.72 * duration
    )
    for i, (a, b) in enumerate(zip(coarse, fine[::2], strict=True)):
        assert a.time_s == b.time_s == i * dt
        assert a.position_m == pytest.approx(
            b.position_m, abs=0.0001 if case == "unload" else 0.0005
        )
        if case == "unload":
            assert a.velocity_m_s == pytest.approx(b.velocity_m_s, abs=0.01)
        q, r = (np.array(s.rotation_wxyz) for s in (a, b))
        chord = dist(q / np.linalg.norm(q), r / np.linalg.norm(r))
        assert 4 * asin(chord / 2) < 0.001


@pytest.mark.parametrize("fault", ["missing", "nan", "negative", "wrong row", "zero"])
def test_bad_native_evidence_aborts(
    monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    import newton

    step = newton.solvers.SolverMuJoCo.step

    def corrupt(solver: Any, *args: object) -> None:
        step(solver, *args)
        data = solver.mj_data
        if fault == "missing":
            data.nefc = 0
        elif fault == "zero":
            data.efc_force[0] = 0.0
        elif fault == "wrong row":
            data.efc_id[0] += 1
        else:
            data.efc_force[0] = float("nan") if fault == "nan" else -1.0

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", corrupt)
    with pytest.raises(ValueError, match="line limit|Invalid tension"):
        run("hang")


def test_reset_rebuilds_identical_episodes_in_any_order() -> None:
    for refined in (False, True):
        first = {}
        for case in ("hang", "swing", "unload"):
            first[case] = run(case, refined=refined)
            assert run(case, refined=refined) == first[case]
        for case, trace in first.items():
            assert run(case, refined=refined) == trace


def test_command_reports_measured_cases_and_replay() -> None:
    import subprocess
    import sys

    result = subprocess.run(
        [sys.executable, "-m", "experiments.block_suspension"],
        check=True,
        capture_output=True,
        text=True,
    )
    for label in ("117.720 N", "pitch", "unloaded", "reloaded", "replay"):
        assert result.stdout.count(label) == 2


def test_wrong_release_direction_at_same_span_fails(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import newton

    load = newton.ModelBuilder.add_mjcf

    def mirror(builder: Any, xml: str) -> None:
        import xml.etree.ElementTree as ET

        root = ET.fromstring(xml)
        block = root.find("worldbody/body")
        assert block is not None
        x, y, z = block.attrib["pos"].split()
        block.set("pos", f"{0.86 - float(x)} {y} {z}")
        load(builder, ET.tostring(root, encoding="unicode"))

    monkeypatch.setattr(newton.ModelBuilder, "add_mjcf", mirror)
    with pytest.raises(ValueError, match="release position"):
        run("swing")
