"""Check the compiled receiver and load on the locked CPU backend."""

import os
from math import cos, sin
from typing import Any

import pytest

pytestmark = [
    pytest.mark.cpu,
    pytest.mark.skipif(
        os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
        reason="Set BRICS_RUN_CPU_TESTS=1 to check seat transfer on CPU",
    ),
]


def test_collision_surfaces_match_the_finite_guide_drawing() -> None:
    from .receiver import clearances

    readings = clearances()
    assert len(readings) == 9
    for i, y in enumerate((0, -0.008)):
        high, mid, low = readings[3 * i : 3 * i + 3]
        assert all(not high[face] for face in ("Front", "Rear", "Left", "Right"))
        for gaps, height in zip((high, mid, low), (0.5, 0.4, 0.32), strict=True):
            assert min(gaps["Seat"].values()) == pytest.approx(height, abs=1e-5)
        for j in range(2):
            assert mid["Front"][f"Band{j}"] == pytest.approx(0.009 + y, abs=1e-5)
            assert f"Rivet{j}_0" not in mid["Front"]
            assert low["Front"][f"Rivet{j}_0"] == pytest.approx(0.004 + y, abs=1e-5)
            assert f"Rivet{j}_1" not in low["Front"]
        for g in (mid, low):
            for face, value in (("Rear", 0.009 - y), ("Left", 0.010), ("Right", 0.010)):
                assert min(g[face].values()) == pytest.approx(value, abs=1e-5)
    # The proxy clears at both turns and sits 3 mm above the seat at home.
    assert 0.252 - 0.36 * sin(0.02) - 0.24 * cos(0.02) == pytest.approx(
        0.004848, abs=1e-6
    )
    for gaps, i in zip(readings[6:8], (1, 0), strict=True):
        assert gaps["Front"][f"Rivet{i}_0"] == pytest.approx(-0.001590, abs=1e-5)
        assert gaps["Front"][f"Rivet{1 - i}_0"] == pytest.approx(0.009209, abs=1e-5)
        assert gaps["Rear"][f"Band{1 - i}"] == pytest.approx(0.003229, abs=1e-5)
        for face in ("Left", "Right"):
            assert gaps[face]["Casting"] == pytest.approx(0.005672, abs=1e-5)
    seat = readings[-1]["Seat"]
    assert seat["Casting"] == pytest.approx(0.003, abs=1e-5)
    for band in ("Band0", "Band1"):
        assert seat[band] == pytest.approx(0, abs=1e-5)


@pytest.mark.parametrize(
    "name,field,reason",
    [
        ("Rivet1_0", "missing", "collision solid"),
        ("Band0", "raised", "Band0"),
        ("Band1", "owner", "owner"),
        ("Front", "shift", "Front"),
        ("Front", "skew", "orientation"),
        ("Seat", "mask", "mask"),
        ("Seat", "friction", "friction"),
        ("Seat", "margin", "margin"),
    ],
)
def test_corrupt_surfaces_are_rejected(
    monkeypatch: pytest.MonkeyPatch, name: str, field: str, reason: str
) -> None:
    import newton

    from .receiver import clearances

    if field == "missing":
        import re

        add = newton.ModelBuilder.add_mjcf

        def remove_cap(builder: Any, xml: str) -> Any:
            return add(builder, re.sub(f'<geom name="{name}"[^>]+/>', "", xml))

        monkeypatch.setattr(newton.ModelBuilder, "add_mjcf", remove_cap)
        with pytest.raises(ValueError, match=reason):
            clearances()
        return
    original = newton.solvers.SolverMuJoCo

    def corrupt(*args: Any, **kwargs: Any) -> Any:
        solver = original(*args, **kwargs)
        m = solver.mj_model
        g = next(i for i in range(m.ngeom) if f"/{name}_" in m.geom(i).name)
        if field == "owner":
            m.geom_bodyid[g] = 1
        elif field == "skew":
            m.geom_quat[g] = (cos(4e-6), 0, 0, sin(4e-6))
        elif field == "mask":
            m.geom_conaffinity[g] = 0
        elif field == "friction":
            m.geom_friction[g, 0] = 0.2
        elif field == "margin":
            m.geom_margin[g] = 1e-6
        else:
            m.geom_pos[g, 2 if field == "raised" else 1] += 0.001
        return solver

    monkeypatch.setattr(newton.solvers, "SolverMuJoCo", corrupt)
    with pytest.raises(ValueError, match=reason):
        clearances()


def test_omitted_details_clear_the_rim_at_all_drawing_poses() -> None:
    from experiments.hook_load.fit import block_design

    _, drawing = block_design(1)
    omitted = {
        k: v
        for k, v in drawing.items()
        if not k.startswith(("Band", "Rivet", "Casting"))
    }
    assert set(omitted) == {
        "Plate",
        "Foot",
        "Lug",
        "Pin",
        "PinCap",
        "Mark0",
        "Mark1",
        "Mark2",
    }
    for lower, upper in omitted.values():
        # Even the lowest omitted point at 320 mm clears the 420 mm guides.
        # Home, with no offset, needs the full opening instead.
        assert lower[2] - 0.647 + 0.320 > 0.420
        assert 0.060 < lower[0] < upper[0] < 0.800
        assert -0.252 < lower[1] < upper[1] < 0.252
        assert lower[2] > 0.647


def test_zero_request_touches_without_sustaining_the_design_share() -> None:
    from .seat import run

    trial = run("stop")
    assert len(trial.frames) == 4251
    assert len(trial.contacts) == 4250
    assert trial.gap_m[0] == pytest.approx(0.4996, abs=1e-6)
    first = next(i for i, gap in enumerate(trial.gap_m) if gap <= 0)
    assert all(not rows for rows in trial.contacts[:first])
    assert {c.band for c in trial.contacts[first]} == {"Band1"}
    assert all(c.speed_m_s < 0 and c.normal_n > 0 for c in trial.contacts[first])
    import numpy as np

    block = trial.frames[first].block
    for c in trial.contacts[first]:
        expected = np.dot(c.normal, block.velocity_m_s) + np.dot(
            np.cross(np.subtract(c.position_m, block.position_m), c.normal),
            block.omega_rad_s,
        )
        assert c.speed_m_s == pytest.approx(expected, abs=1e-9)
        # Omitting rotation must fail even the independent speed comparison.
        assert c.speed_m_s != pytest.approx(
            np.dot(c.normal, block.velocity_m_s), abs=1e-9
        )
    # A one-interval shift attributes an impulse to a flight interval.
    assert sum(c.normal_n for c in trial.contacts[first]) * 0.002 > 24e-6
    assert max(sum(c.normal_n for c in rows) for rows in trial.contacts[-250:]) < 1


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("omit", "momentum"),
        ("reverse", "normal"),
        ("guide", "pair"),
        ("swap", "surface"),
        ("point", "surface"),
        ("address", "row"),
        ("stage", "input stage"),
        ("moment", "momentum"),
        ("capacity", "capacity"),
        ("line", "line limit"),
    ],
)
def test_bad_native_reaction_is_rejected(
    monkeypatch: pytest.MonkeyPatch, fault: str, reason: str
) -> None:
    import newton

    from .seat import run

    step = newton.solvers.SolverMuJoCo.step

    def corrupt(solver: Any, *args: Any) -> None:
        step(solver, *args)
        d = solver.mj_data
        if not d.ncon:
            return
        c = d.contact[0]
        if fault == "omit":
            d.efc_force[c.efc_address] = 0
        elif fault == "reverse":
            c.frame[:3] *= -1
        elif fault == "guide":
            c.geom[0] = next(
                i
                for i in range(solver.mj_model.ngeom)
                if "/Front_" in solver.mj_model.geom(i).name
            )
        elif fault == "swap":
            c.geom[1] = next(
                i
                for i in range(solver.mj_model.ngeom)
                if "/Band0_" in solver.mj_model.geom(i).name
            )
        elif fault == "point":
            c.pos[2] += 0.01
        elif fault == "address":
            c.efc_address = -1
        elif fault == "stage":
            d.xipos[2] = d.qpos[2:5]
        elif fault == "moment":
            c.pos[0] += 0.01 if c.pos[0] < 0.16 else -0.01
        elif fault == "capacity":
            d.warning[0].number = 1
        else:
            import mujoco

            row = list(d.efc_type).index(mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON)
            d.efc_id[row] = -1

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", corrupt)
    with pytest.raises(ValueError, match=reason):
        run("stop")


@pytest.mark.parametrize(
    "case,expected", [("stop", "touch"), ("short", "clear"), ("seat", "partial")]
)
def test_only_a_sustained_reaction_counts_as_transfer(case: str, expected: str) -> None:
    from .seat import run

    trial = run(case)
    assert trial.outcome == expected
    assert trial.frames[0].input_m_s is None
    tail = trial.frames[-250:]
    for frame, line, rows in zip(
        tail, trial.line_z_n[-250:], trial.contacts[-250:], strict=True
    ):
        assert frame.effort_n is not None
        seat = sum(c.normal_n * c.normal[2] for c in rows)
        assert seat + line == pytest.approx(117.72, abs=0.5)
        assert frame.effort_n[1] == pytest.approx(117.72 + line, abs=0.5)
        if case == "seat":
            assert frame.input_m_s == pytest.approx((0, -0.01))
            assert {c.band for c in rows if c.normal_n > 0} == {"Band0", "Band1"}
            assert seat == pytest.approx(36, abs=1)
            assert line == pytest.approx(81.72, abs=1)
            assert frame.effort_n[1] == pytest.approx(199.44, abs=1)
        else:
            assert frame.input_m_s == (0, 0)
            assert line == pytest.approx(117.72, abs=1)
            assert seat < 1
    if case == "short":
        assert not any(trial.contacts)
        assert min(trial.gap_m) > 0.010
        assert trial.frames[-1].support_m[2] == pytest.approx(1.27, abs=1e-4)
    else:
        assert min(trial.gap_m) < 0


def test_command_reports_what_carried_the_load_and_replays_from_reset() -> None:
    import subprocess
    import sys

    result = subprocess.run(
        [sys.executable, "-m", "experiments.block_suspension.seat"],
        check=True,
        capture_output=True,
        text=True,
    )
    for text in (
        "seat: partial",
        "stop: touch",
        "short: clear",
        "Exact replay",
        "Band0",
        "Band1",
        "closure",
        "line",
        "drive",
        "N s",
    ):
        assert text in result.stdout


def test_equal_duration_inputs_preserve_the_event_and_load_split() -> None:
    from math import dist

    from .seat import run
    from .travel import run as drive

    baseline = run("seat")
    free = drive("travel")
    start = next(i for i, g in enumerate(baseline.gap_m) if g <= 0)
    # Contact rows are evaluated on the closing endpoint. Flight through
    # that endpoint should match the no-contact control.
    # The seat uses a tighter native convergence tolerance. Keep the
    # commands exact and compare states within 1 µm, 1 µm/s and 1 mN.
    for a, b in zip(baseline.frames[: start + 1], free[: start + 1], strict=True):
        assert a.input_m_s == b.input_m_s
        assert a.block.time_s == b.block.time_s
        assert dist(a.support_m, b.support_m) < 1e-6
        assert dist(a.velocity_m_s, b.velocity_m_s) < 1e-6
        assert dist(a.block.position_m, b.block.position_m) < 1e-6
        assert dist(a.block.velocity_m_s, b.block.velocity_m_s) < 1e-6
        assert dist(a.block.rotation_wxyz, b.block.rotation_wxyz) < 1e-6
        assert dist(a.block.omega_rad_s, b.block.omega_rad_s) < 1e-6
        if a.block.time_s:
            assert a.effort_n == pytest.approx(b.effort_n, abs=0.001)
            assert a.block.tension_n == pytest.approx(b.block.tension_n, abs=0.001)
    first_speed = min(c.speed_m_s for c in baseline.contacts[start])
    for refined, tau in ((True, 0.020), (False, 0.016), (False, 0.024)):
        trial = run("seat", refined=refined, time_constant_s=tau)
        dt = 0.001 if refined else 0.002
        step = 2 if refined else 1
        assert trial.outcome == baseline.outcome == "partial"
        assert len(trial.frames) == 4250 * step + 1
        for i, (a, b) in enumerate(
            zip(baseline.frames, trial.frames[::step], strict=True)
        ):
            assert a.block.time_s == b.block.time_s == i * 0.002
            assert dist(a.block.position_m, b.block.position_m) < 0.00075
            assert dist(a.support_m, b.support_m) < 0.00075
            for sub in trial.frames[i * step + 1 : (i + 1) * step + 1]:
                assert sub.input_m_s == baseline.frames[i + 1].input_m_s
        event = next(i for i, g in enumerate(trial.gap_m) if g <= 0)
        assert abs(event * dt - start * 0.002) < 0.010
        assert min(c.speed_m_s for c in trial.contacts[event]) == pytest.approx(
            first_speed, abs=0.005
        )
        assert min(trial.gap_m) == pytest.approx(min(baseline.gap_m), abs=0.0002)
        assert max(trial.seat_z_n) == pytest.approx(max(baseline.seat_z_n), rel=0.3)
        assert sum(trial.seat_z_n) * dt == pytest.approx(
            sum(baseline.seat_z_n) * 0.002, rel=0.05
        )
        assert sum(trial.line_z_n) * dt == pytest.approx(
            sum(baseline.line_z_n) * 0.002, abs=0.001 * 117.72 * 8.5
        )
        for axis in (0, 1):
            impulses = [
                h * sum(f.effort_n[axis] for f in t.frames if f.effort_n is not None)
                for t, h in ((trial, dt), (baseline, 0.002))
            ]
            assert abs(impulses[0] - impulses[1]) < 0.001 * 117.72 * 8.5
        # Independent scalar equilibrium of the upper limit. The two masses
        # give 1/12 + 1/12 inverse kg. At 81.72 N the root is 0.458 mm.
        for f in trial.frames[-round(0.5 / dt) :]:
            assert f.block.span_m == pytest.approx(0.750458, abs=5e-6)


def test_a_single_unloaded_band_interval_breaks_the_required_hold() -> None:
    from dataclasses import replace

    from .seat import run

    trial = run("seat")
    rows = list(trial.contacts)
    # Preserve the exact aggregate force but assign it all to one band
    # for just one interval in the middle of the final half-second.
    rows[-125] = tuple(replace(c, band="Band1") for c in rows[-125])
    interrupted = replace(trial, contacts=tuple(rows))
    assert interrupted.seat_z_n == trial.seat_z_n
    assert interrupted.outcome != "partial"


def test_stiffer_contact_at_zero_request_still_balances_every_step() -> None:
    from .seat import run

    assert run("stop", time_constant_s=0.016).outcome == "touch"
