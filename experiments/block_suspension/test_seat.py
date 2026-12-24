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
