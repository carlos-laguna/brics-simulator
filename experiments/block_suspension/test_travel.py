"""Check the two driven slides and the free block on native CPU."""

import os
from math import dist
from typing import Any

import pytest

from .travel import Frame, run

pytestmark = [
    pytest.mark.cpu,
    pytest.mark.skipif(
        os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
        reason="Set BRICS_RUN_CPU_TESTS=1 to run support travel on CPU",
    ),
]


def test_held_support_carries_two_weights() -> None:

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
        ("jnt_margin", (1,), 0.01, "margin"),
        ("site_pos", (0, 0), 0.001, "local pins"),
        ("tendon_range", (0, 0), 0.1, "line range"),
        ("actuator_forcerange", (1, 1), 220, "effort"),
        ("actuator_trnid", (1, 0), 0, "transmission"),
    ],
)
def test_wrong_compilation_aborts_before_stepping(
    monkeypatch: pytest.MonkeyPatch,
    field: str,
    index: tuple[int, ...],
    value: float,
    reason: str,
) -> None:
    import newton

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
    assert np.max(abs(actual[(t[1:] >= 2) & (t[1:] <= 2.5), 0] - 0.03)) < 0.001
    q = np.array([s.block.rotation_wxyz for s in trace])
    pitch = np.arcsin(2 * (q[:, 1] * q[:, 3] + q[:, 0] * q[:, 2]))
    assert min(pitch[t < 4.5]) < -0.002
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


def test_command_reports_travel_and_exact_replay_on_both_grids() -> None:
    import subprocess
    import sys

    result = subprocess.run(
        [sys.executable, "-m", "experiments.block_suspension.travel"],
        check=True,
        capture_output=True,
        text=True,
    )
    for label in ("235.44 N", "30.15 mm", "500.00 mm", "299.436 mm", "Exact replay"):
        assert result.stdout.count(label) == 2


def test_globally_disabled_speed_limit_stops_before_motion(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import mujoco
    import newton

    original = newton.solvers.SolverMuJoCo

    def disable(*args: object, **kwargs: object) -> Any:
        solver = original(*args, **kwargs)
        solver.mj_model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CLAMPCTRL)
        monkeypatch.setattr(solver, "step", lambda *args: pytest.fail("stepped"))
        return solver

    monkeypatch.setattr(newton.solvers, "SolverMuJoCo", disable)
    with pytest.raises(ValueError, match="disabled"):
        run("hold")


def _check_balance(trace: list[Frame]) -> None:
    """Reconstruct the rotating eye, both reactions and Euler endpoint updates."""
    import mujoco
    import numpy as np

    dt = trace[1].block.time_s
    block = [s.block for s in trace]
    rotations = np.empty((len(block), 3, 3))
    for b, r in zip(block, rotations, strict=True):
        q = np.array(b.rotation_wxyz)
        assert np.linalg.norm(q) == pytest.approx(1, abs=1e-6)
        mujoco.mju_quat2Mat(r.ravel(), q / np.linalg.norm(q))
    lever = rotations @ [0, 0, 0.2]
    p = np.array([b.position_m for b in block])
    pin = np.array([s.support_m for s in trace])
    line = pin - (p + lever)
    length = np.linalg.norm(line, axis=1)
    np.testing.assert_allclose(length, [b.span_m for b in block], atol=1e-6, rtol=0)
    tension = np.array([b.tension_n for b in block[1:]], dtype=float)
    assert np.all(tension > 0)
    pull = line[:-1] * (tension / length[:-1])[:, None]
    effort = np.array([s.effort_n for s in trace[1:]], dtype=float)
    v = np.array([b.velocity_m_s for b in block])
    support_v = np.array([s.velocity_m_s for s in trace])
    for position, velocity in ((p, v), (pin, support_v)):
        np.testing.assert_allclose(
            np.diff(position, axis=0), dt * velocity[1:], atol=5e-7, rtol=0
        )

    inertia = (
        rotations @ np.diag([0.6084, 0.3204, 0.7488]) @ rotations.transpose(0, 2, 1)
    )
    omega = np.array([b.omega_rad_s for b in block])
    h = np.einsum("nij,nj->ni", inertia, omega)
    weight = 12 * 9.81
    for momentum, force, local, total in (
        (12 * v, pull - [0, 0, weight], 24e-6, 0.0012),
        (12 * support_v[:, ::2], effort - pull[:, ::2] - [0, weight], 24e-6, 0.0012),
        (h, np.cross(lever[:-1], pull), 2e-6, 0.0001),
    ):
        error = np.diff(momentum, axis=0) - dt * force
        assert np.max(abs(error)) < local
        assert np.max(abs(error.sum(axis=0))) < total
    # Pairing the same impulses with the next input must fail.
    assert (
        np.max(abs(12 * np.diff(v, axis=0)[:-1] - dt * (pull[1:] - [0, 0, weight])))
        > 24e-6
    )

    tail = round(0.5 / dt) + 1
    # Recover vertical drop from measured length, horizontal offset and attitude.
    measured = np.array([b.span_m for b in block])
    drop = np.sqrt(measured**2 - np.sum(line[:, :2] ** 2, axis=1))
    predicted = pin[:, 2] - drop - lever[:, 2]
    np.testing.assert_allclose(predicted, p[:, 2], atol=1e-6, rtol=0)
    assert np.max(np.linalg.norm(v[-tail:], axis=1)) < 0.005
    assert np.max(np.linalg.norm(omega[-tail:], axis=1)) < 0.01
    assert np.max(abs(tension[-tail:] - weight)) < weight * 0.001
    assert np.max(abs(effort[-tail:, 1] - 2 * weight)) < 2 * weight * 0.001
    # Chord to the initial quaternion bounds the whole orientation, including yaw.
    q = np.array([b.rotation_wxyz for b in block])
    assert np.max(np.linalg.norm(q[-tail:] - q[0], axis=1)) < 0.001
    np.testing.assert_allclose(length[-tail:], 0.750564221, atol=5e-6, rtol=0)


@pytest.mark.parametrize("case", ["hold", "travel"])
def test_reactions_and_common_times_after_reset(case: str) -> None:
    import numpy as np

    grids = []
    for refined in (False, True):
        trace = run(case, refined=refined)
        assert run(case, refined=refined) == trace
        _check_balance(trace)
        grids.append(trace)
    coarse, fine = grids
    for a, b in zip(coarse, fine[::2], strict=True):
        assert a.block.time_s == b.block.time_s
        assert dist(a.support_m, b.support_m) < 0.00075
        assert dist(a.block.position_m, b.block.position_m) < 0.00075
        assert dist(a.block.rotation_wxyz, b.block.rotation_wxyz) < 0.0005
        assert dist(a.velocity_m_s, b.velocity_m_s) < 0.005
        assert dist(a.block.velocity_m_s, b.block.velocity_m_s) < 0.005
    np.testing.assert_array_equal(
        [s.input_m_s for s in coarse[1:]], [s.input_m_s for s in fine[1::2]]
    )
    loads = [
        np.array(
            [
                (s.block.tension_n, *s.effort_n)
                for s in rows[1:]
                if s.effort_n is not None
            ],
            dtype=float,
        )
        for rows in grids
    ]
    np.testing.assert_allclose(
        np.max(abs(loads[0]), axis=0), np.max(abs(loads[1]), axis=0), rtol=0.1
    )
    np.testing.assert_allclose(
        loads[0].sum(axis=0) * 0.002,
        loads[1].sum(axis=0) * 0.001,
        atol=0.001 * 117.72 * 8.5,
        rtol=0,
    )
    if case == "travel":
        brackets = []
        for rows in grids:
            # Times are right edges of adjacent endpoint brackets.
            brackets.append(
                [
                    next(s.block.time_s for s in rows if s.support_m[0] >= 0.431),
                    next(s.block.time_s for s in rows if s.support_m[2] <= 1.749),
                    next(
                        s.block.time_s for s in rows if s.block.position_m[2] <= 0.300
                    ),
                ]
            )
        assert np.all(abs(np.subtract(*brackets)) < [0.004, 0.004, 0.020])
