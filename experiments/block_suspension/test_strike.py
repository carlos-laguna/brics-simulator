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
