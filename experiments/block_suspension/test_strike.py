"""Falsify a top strike using finite features and actual CPU reactions."""

import os
from math import cos, sin, sqrt

import pytest

pytestmark = [
    pytest.mark.cpu,
    pytest.mark.skipif(
        os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
        reason="Set BRICS_RUN_CPU_TESTS=1 to check guide strikes on CPU",
    ),
]


def test_pitched_bottom_crosses_the_inner_edge_before_its_outer_vertices() -> None:
    from math import tan

    from .guide import clearance

    # Rotate the home yaw about world Y. No bottom vertex in the slab
    # reaches the top, but the underside cuts the inner edge of the guide.
    pitch = -0.010
    w, y = cos(pitch / 2) / sqrt(2), sin(pitch / 2) / sqrt(2)
    x, z = 0.444, 0.71342
    result = clearance((x, 0, z), (w, y, y, w))
    vertex = z - 0.360 * sin(pitch) - 0.150 * cos(pitch) - 0.567
    edge = z - (0.800 - x) * tan(pitch) - 0.150 / cos(pitch) - 0.567
    assert vertex > 2e-5 and edge < -2e-5
    assert result.gap_m == pytest.approx(edge, abs=1e-6)


def test_only_the_overhanging_side_can_reach_the_top() -> None:
    from .guide import clearance

    home = (sqrt(0.5), 0.0, 0.0, sqrt(0.5))
    for x, width in (
        (0.430, -0.010),
        (0.4399, -0.0001),
        (0.4401, 0.0001),
        (0.444, 0.004),
    ):
        result = clearance((x, 0, 0.7169), home)
        assert result.overlap_m == pytest.approx(width, abs=1e-6)
        assert result.bottom_m == pytest.approx(-0.0001, abs=1e-6)
        if width > 0:
            assert result.gap_m == pytest.approx(-0.0001, abs=1e-6)
        else:
            assert result.gap_m is None


@pytest.mark.parametrize(
    "x,y,z,reason",
    [
        (0.440, 0.0, 0.717, "ambiguous"),
        (0.416, 0.0, 0.717, "Casting"),
        (0.444, 0.013, 0.717, "Casting"),
        (0.444, -0.012, 0.717, "Casting"),
        (0.430, -0.010, 0.719, "Band"),
        (0.430, -0.006, 0.680, "Rivet"),
        (0.430, 0.0, 0.300, "seat"),
    ],
)
def test_unresolved_edge_and_other_surfaces_fail(
    x: float, y: float, z: float, reason: str
) -> None:
    from .guide import clearance

    with pytest.raises(ValueError, match=reason):
        clearance((x, y, z), (sqrt(0.5), 0, 0, sqrt(0.5)))


def test_measured_top_strike_has_a_closing_point_and_a_recovery() -> None:
    from .strike import run

    trial = run("offset")
    assert len(trial.frames) == len(trial.clearances) == 4251
    assert len(trial.contacts) == 4250
    first = next(
        i
        for i, c in enumerate(trial.clearances)
        if c.gap_m is not None and c.gap_m <= 0
    )
    assert all(not rows for rows in trial.contacts[:first])
    assert trial.clearances[first].overlap_m > 0.0005
    assert trial.contacts[first]
    assert all(
        c.solid == "Casting" and c.surface == "Right" for c in trial.contacts[first]
    )
    assert any(c.normal_n > 0 and c.speed_m_s < -0.002 for c in trial.contacts[first])
    assert not any(trial.contacts[-250:])
    assert min(c.bottom_m for c in trial.clearances[-250:]) > 0.005


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("swap", "normal"),
        ("side", "normal"),
        ("tilt", "normal"),
        ("wrong guide", "pair"),
        ("missing row", "row"),
        ("warning", "warning"),
        ("additional support", "external"),
        ("wrong face", "witness"),
        ("outside bevel", "witness"),
        ("omit", "momentum"),
        ("moment", "momentum"),
        ("late", "momentum"),
    ],
)
def test_false_evidence_invalidates_the_measurement(
    monkeypatch: pytest.MonkeyPatch, fault: str, reason: str
) -> None:
    from typing import Any

    import newton

    from .strike import run

    step = newton.solvers.SolverMuJoCo.step
    previous = 0.0

    def corrupt(solver: Any, *args: Any) -> None:
        nonlocal previous
        step(solver, *args)
        data = solver.mj_data
        if not data.ncon:
            return
        c = data.contact[0]
        if fault == "swap":
            c.geom[:] = c.geom[::-1].copy()
        elif fault == "side":
            c.frame[:3] = (-1, 0, 0)
        elif fault == "tilt":
            # Equal and opposite errors hide in the first resultant.
            if not previous:
                previous = 1
                for point, sign in zip(data.contact, (-1, 1), strict=True):
                    point.frame[:3] *= cos(0.01)
                    point.frame[1] = sign * sin(0.01)
        elif fault == "wrong guide":
            m = solver.mj_model
            c.geom[0] = next(i for i in range(m.ngeom) if "/Left_" in m.geom(i).name)
        elif fault == "missing row":
            c.efc_address = -1
        elif fault == "warning":
            data.warning[0].number = 1
        elif fault == "additional support":
            data.xfrc_applied[2, 2] = 1
        elif fault == "wrong face":
            c.pos[2] -= 0.001
        elif fault == "outside bevel":
            c.pos[1] = 0.239
        elif fault == "omit":
            data.efc_force[c.efc_address] = 0
        elif fault == "moment":
            # Remain on the same face and preserve the resultant force.
            c.pos[1] *= 0.9
        else:
            row = c.efc_address
            previous, data.efc_force[row] = data.efc_force[row], previous

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", corrupt)
    with pytest.raises(ValueError, match=reason):
        run("offset")


def test_clear_control_descends_just_as_far_and_a_candidate_is_insufficient() -> None:
    from dataclasses import replace

    from .strike import run

    strike = run("offset")
    control = run("centred")
    assert (control.outcome, strike.outcome) == ("clear", "strike")
    assert not any(control.contacts)
    assert min(c.bottom_m for c in control.clearances) < -0.005
    assert all(c.overlap_m < -0.009 for c in control.clearances if c.bottom_m <= 0)
    for trial, offset in ((control, 0), (strike, 0.014)):
        inputs = [s.input_m_s for s in trial.frames if s.input_m_s is not None]
        assert len(inputs) == 4250
        assert 0.002 * sum(x for x, _ in inputs) == pytest.approx(offset, abs=1e-8)
        assert 0.002 * sum(min(z, 0) for _, z in inputs) == pytest.approx(-0.088)
        assert 0.002 * sum(max(z, 0) for _, z in inputs) == pytest.approx(0.030)
        assert min(f.support_m[2] for f in trial.frames) == pytest.approx(
            1.662, abs=0.0005
        )
    for a, b in zip(strike.frames[1:], control.frames[1:], strict=True):
        assert a.input_m_s is not None and b.input_m_s is not None
        assert a.input_m_s[1] == b.input_m_s[1]
    for scale in (0.0, 0.001):
        rows = tuple(
            tuple(replace(c, normal_n=c.normal_n * scale) for c in row)
            for row in strike.contacts
        )
        assert replace(strike, contacts=rows).outcome == "unresolved"
    assert replace(strike, clearances=control.clearances).outcome == "unresolved"
    assert (
        replace(control, clearances=(control.clearances[0],) * 4251).outcome
        == "unresolved"
    )


def test_command_distinguishes_candidate_force_and_reporting_time() -> None:
    import re
    import subprocess
    import sys

    result = subprocess.run(
        [sys.executable, "-m", "experiments.block_suspension.strike"],
        check=True,
        capture_output=True,
        text=True,
    )
    report = result.stdout[result.stdout.index("centred: clear") :]
    times = re.findall(r"first load ([\d.]+) s \(reported ([\d.]+) s", report)
    intervals = [s for s in report.splitlines() if "positive-load intervals" in s]
    for (start, end), line, dt in zip(times, intervals, (0.002, 0.001), strict=True):
        assert float(end) - float(start) == pytest.approx(dt)
        assert f"[{start}, " in line
        assert "), [" in line
    for text in (
        "centred: clear",
        "offset: strike",
        "Casting on Right top",
        "closure",
        "candidate",
        "first load",
        "reported",
        "mm/s",
        "impulse",
        "N s",
        "positive-load intervals",
        "last load",
        "separated",
        "Exact replay from reset",
    ):
        assert report.count(text) == 2


@pytest.mark.parametrize("case", ["centred", "offset", "nearby"])
def test_same_classification_across_grids_and_contact_settings(case: str) -> None:
    from math import dist

    import numpy as np

    from .strike import Trial, run

    def impact(trial: Trial) -> tuple[float, float, float]:
        # Scalar triple product with the pre-response state, independent
        # of the reader's point-velocity calculation.
        i = next(i for i, f in enumerate(trial.normal_n) if f > 0)
        block = trial.frames[i].block
        points = [c for c in trial.contacts[i] if c.normal_n > 0]
        for c in points:
            arm = np.subtract(c.position_m, block.position_m)
            translation = np.dot(c.normal, block.velocity_m_s)
            expected = translation + np.dot(np.cross(arm, c.normal), block.omega_rad_s)
            assert c.speed_m_s == pytest.approx(expected, abs=1e-9)
            assert abs(c.speed_m_s - translation) > 0.001
        return (
            block.time_s,
            min(c.speed_m_s for c in points),
            min(c.distance_m for row in trial.contacts for c in row),
        )

    def impulses(trial: Trial) -> list[float]:
        dt = trial.frames[1].block.time_s
        drive = [f.effort_n for f in trial.frames if f.effort_n is not None]
        return [
            dt * sum(trial.line_z_n),
            *(dt * sum(axis) for axis in zip(*drive, strict=True)),
        ]

    baseline = run(case)
    expected = "clear" if case == "centred" else "strike"
    assert baseline.outcome == expected
    for refined in (False, True):
        for tau in (0.016, 0.020, 0.024):
            if not refined and tau == 0.020:
                continue
            trial = run(case, refined=refined, time_constant_s=tau)
            assert trial.outcome == expected
            stride = 2 if refined else 1
            for i, (a, b) in enumerate(
                zip(baseline.frames, trial.frames[::stride], strict=True)
            ):
                assert a.block.time_s == b.block.time_s == 0.002 * i
                assert dist(a.block.position_m, b.block.position_m) < 0.00075
                assert dist(a.support_m, b.support_m) < 0.00075
                for f in trial.frames[i * stride + 1 : (i + 1) * stride + 1]:
                    assert f.input_m_s == baseline.frames[i + 1].input_m_s
            assert impulses(trial) == pytest.approx(
                impulses(baseline), abs=0.001 * 117.72 * 8.5
            )
            if case == "centred":
                assert trial.impulse_n_s == 0
                continue
            t, v, depth = impact(baseline)
            time, speed, penetration = impact(trial)
            assert abs(t - time) < 0.010
            assert abs(v - speed) < 0.005
            assert abs(depth - penetration) < 0.0002
            assert max(trial.normal_n) == pytest.approx(
                max(baseline.normal_n), rel=0.30
            )
            assert trial.impulse_n_s == pytest.approx(baseline.impulse_n_s, rel=0.05)
