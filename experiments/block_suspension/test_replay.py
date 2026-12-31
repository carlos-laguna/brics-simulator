"""Check replay against the measured trials, independently of the display."""

import json
import os
import subprocess
import sys
from dataclasses import asdict, replace
from html.parser import HTMLParser
from itertools import product
from math import dist
from pathlib import Path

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


@pytest.fixture(scope="module")
def page(trials: tuple[Trials, Trials]) -> str:
    from .replay import capture, render

    coarse, fine = (capture(*cases) for cases in trials)
    before = hash((coarse, fine))
    html = render(coarse, fine)
    assert hash((coarse, fine)) == before
    return html


def test_document_keeps_every_field_on_both_grids(
    trials: tuple[Trials, Trials], page: str
) -> None:
    marker = '<script id="trials" type="application/json">'
    assert page.count(marker) == 1
    data = json.loads(page.split(marker)[1].split("</script>")[0])
    assert set(data) == {"1", "2"}
    for ms, records in zip(("2", "1"), trials, strict=True):
        grid = data[ms]
        assert grid["step_ms"] == int(ms)
        assert len(grid["fixed"]) == 5 and len(grid["moving"]) == 7
        for i, name in enumerate(("seat", "offset", "centred")):
            trial = records[i]
            expected = json.loads(json.dumps(asdict(trial)))
            assert grid[name] == {**expected, "outcome": trial.outcome}
    # The same 2 ms slot can contain both a clear and a loaded input.
    assert data["1"]["offset"]["contacts"][6056] == []
    for ms, i in (("1", 6057), ("2", 3028)):
        offset = data[ms]["offset"]
        assert len(offset["contacts"][i]) == 2
        assert all(c["normal_n"] > 0 for c in offset["contacts"][i])
        assert offset["frames"][i + 1]["block"]["time_s"] == 6.058


def test_page_offers_exact_and_slider_seeking_without_external_files(page: str) -> None:
    controls = set()

    class Reader(HTMLParser):
        def handle_starttag(
            self, tag: str, attrs: list[tuple[str, str | None]]
        ) -> None:
            fields = dict(attrs)
            assert not fields.keys() & {"src", "href", "srcset", "poster", "action"}
            if tag == "input" and fields.get("type") in {"range", "number"}:
                assert fields.get("min") == "0" and fields.get("step") == "1"
                assert fields.get("aria-label")
                controls.add(fields["type"])

    reader = Reader()
    reader.feed(page)
    reader.close()
    assert controls == {"range", "number"}


def test_render_rejects_swapped_grids_or_different_models(
    trials: tuple[Trials, Trials],
) -> None:
    from .replay import capture, render

    coarse, fine = (capture(*cases) for cases in trials)
    for pair in ((fine, coarse), (coarse, coarse)):
        with pytest.raises(ValueError, match="grid"):
            render(*pair)
    with pytest.raises(ValueError, match="geometry"):
        render(coarse, replace(fine, fixed=fine.fixed[:-1]))


def test_saved_command_repeats_the_measured_page_in_a_fresh_process(
    page: str, tmp_path: Path
) -> None:
    target = tmp_path / "placement.html"
    command = [sys.executable, "-m", "experiments.block_suspension.replay", str(target)]
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    assert target.is_file()
    assert str(target) in result.stdout
    assert target.read_bytes() == page.encode("utf-8")
    again = subprocess.run(command, check=False, capture_output=True, text=True)
    assert again.returncode == 1 and "already exists" in again.stderr
    assert target.read_bytes() == page.encode("utf-8")
