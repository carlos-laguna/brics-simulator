"""Check replay against the measured trials, independently of the display."""

import os
from dataclasses import replace
from itertools import product
from math import dist

import pytest

from . import seat, strike

pytestmark = [
    pytest.mark.cpu,
    pytest.mark.skipif(
        os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
        reason="Set BRICS_RUN_CPU_TESTS=1 to record placement trials on CPU",
    ),
]

type Trials = tuple[seat.Trial, strike.Trial, strike.Trial]


@pytest.fixture(scope="module")
def trials() -> tuple[Trials, Trials]:
    """Record both grids once, starting each trial from reset."""

    def run(refined: bool) -> Trials:
        return (
            seat.run("seat", refined=refined),
            strike.run("offset", refined=refined),
            strike.run("centred", refined=refined),
        )

    return run(False), run(True)


def test_capture_keeps_both_ends_of_every_step_without_stepping(
    trials: tuple[Trials, Trials], monkeypatch: pytest.MonkeyPatch
) -> None:
    import mujoco
    import newton

    from .replay import capture

    def forbidden(*args: object, **kwargs: object) -> None:
        pytest.fail("Replay advanced the simulation")

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", forbidden)
    monkeypatch.setattr(mujoco, "mj_step", forbidden)
    for ms, inputs in zip((2, 1), trials, strict=True):
        before = hash(inputs)
        record = capture(*inputs)
        assert record.step_ms == ms
        assert (record.seat, record.offset, record.centred) == inputs
        assert hash(inputs) == before
        for trial in (record.seat, record.offset, record.centred):
            n = 8500 // ms
            assert len(trial.frames) == n + 1
            assert len(trial.line_z_n) == len(trial.contacts) == n
            assert trial.frames[0].input_m_s is None
            assert trial.frames[0].block.tension_n is None
            assert trial.frames[n].block.time_s == 8.5
        i = 3028 if ms == 2 else 6057
        assert not record.offset.contacts[i - 1]
        assert len(record.offset.contacts[i]) == 2
        assert record.offset.frames[i + 1].block.time_s == 6.058
        assert record.mean_seat_n == pytest.approx(
            35.98 if ms == 2 else 35.95, abs=0.005
        )
        assert record.mean_line_n == pytest.approx(
            81.74 if ms == 2 else 81.77, abs=0.005
        )


def test_solids_are_pairs_of_rings_in_their_own_frames(
    trials: tuple[Trials, Trials],
) -> None:
    from experiments.hook_load.fit import RECEIVER, block_design, reference_points

    from .receiver import _receiver
    from .replay import capture

    coarse, fine = (capture(*records) for records in trials)
    assert coarse.fixed == fine.fixed and coarse.moving == fine.moving
    assert dict(coarse.fixed).keys() == RECEIVER.keys()
    _, solver = _receiver(0.020)
    model = solver.mj_model
    boxes = {
        model.geom(i).name.split("/")[-1].rsplit("_", 1)[0]: model.geom(i)
        for i in range(model.ngeom)
        if model.geom_bodyid[i] == 0
    }
    for name, vertices in coarse.fixed:
        # The compiled box is exact. Its design dimensions pass through float32.
        box = boxes[name]
        bounds = zip(box.pos - box.size, box.pos + box.size, strict=True)
        assert set(vertices) == set(product(*bounds))
        (x0, y0, z0), (x1, y1, z1) = RECEIVER[name]
        assert len(vertices) == 8
        for corner in product((x0, x1), (y0, y1), (z0 - 0.5, z1 - 0.5)):
            assert min(dist(corner, p) for p in vertices) < 5e-6
    _, design = block_design(1)
    assert len(coarse.moving) == 7
    for name, points in coarse.moving:
        expected = reference_points(name, design[name])
        # Design pose at the drawing height with a quarter turn about Z.
        home = [(0.43 - y, x, 0.8 + z) for x, y, z in points]
        assert len(home) == len(expected)
        for point in expected:
            assert min(dist(point, p) for p in home) < 5e-6
    for name, points in coarse.fixed + coarse.moving:
        half = len(points) // 2
        axis = 0 if name.startswith("Rivet") else 2
        for i, low in enumerate(points[:half]):
            high = points[i + half]
            assert high[axis] > low[axis]
            u, v = (axis + 1) % 3, (axis + 2) % 3
            assert (low[u], low[v]) == (high[u], high[v])
            a, b = points[(i + 1) % half], points[(i + 2) % half]
            assert (a[u] - low[u]) * (b[v] - a[v]) > (a[v] - low[v]) * (b[u] - a[u])


def test_capture_rejects_incomplete_or_substituted_records(
    trials: tuple[Trials, Trials],
) -> None:
    from .replay import capture

    seated, offset, clear = trials[0]
    with pytest.raises(ValueError, match="step report"):
        capture(seated, clear, offset)
    with pytest.raises(ValueError, match="grid"):
        capture(seated, trials[1][1], clear)
    frames = offset.frames
    for extra in ((), (frames[100], frames[100])):
        edited = frames[:100] + extra + frames[101:]
        with pytest.raises(ValueError, match="grid"):
            capture(seated, replace(offset, frames=edited), clear)
    last = 3208
    contacts = offset.contacts
    assert len(contacts[last]) == 2 and not any(c.normal_n for c in contacts[last])
    lost = contacts[:last] + (contacts[last][:1],) + contacts[last + 1 :]
    with pytest.raises(ValueError, match="both bevels"):
        capture(seated, replace(offset, contacts=lost), clear)
