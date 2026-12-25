"""Read back the placement view against independent CPU measurements."""

import os
from dataclasses import replace

import pytest

from . import seat, strike

cpu = pytest.mark.skipif(
    os.environ.get("BRICS_RUN_CPU_TESTS") != "1",
    reason="Set BRICS_RUN_CPU_TESTS=1 to compare placement views on CPU",
)

type Records = tuple[seat.Trial, strike.Trial, strike.Trial]


@pytest.fixture(scope="module", params=[False, True], ids=["2ms", "1ms"])
def records(request: pytest.FixtureRequest) -> Records:
    return (
        seat.run("seat", refined=request.param),
        strike.run("offset", refined=request.param),
        strike.run("centred", refined=request.param),
    )


@cpu
@pytest.mark.cpu
def test_first_load_uses_input_pose_and_the_following_report(records: Records) -> None:
    from .snapshots import compare

    seated, offset, control = records
    result = compare(*records)
    dt = seated.frames[1].block.time_s
    for trial, before, at, time in (
        (seated, result.before_seat, result.seat, 7.342),
        (offset, result.before_strike, result.strike, 6.058 - dt),
    ):
        i = round(time / dt)
        assert not before.contacts and before.gap_m > 0
        assert before.start == trial.frames[i - 1]
        assert at.start == before.end == trial.frames[i]
        assert at.end == trial.frames[i + 1]
        assert at.line_z_n == trial.line_z_n[i]
        assert at.gap_m < 0
        assert sum(c.normal_n for c in at.contacts) > 6
    assert {c.solid for c in result.seat.contacts} == {"Band1"}
    assert {c.solid for c in result.supported.contacts} == {"Band0", "Band1"}
    assert result.supported.end == seated.frames[-1]
    assert result.mean_seat_n == pytest.approx(
        35.98 if dt == 0.002 else 35.95, abs=0.005
    )
    assert result.mean_line_n == pytest.approx(
        81.74 if dt == 0.002 else 81.77, abs=0.005
    )
    assert result.unloaded.contacts and not any(
        c.normal_n for c in result.unloaded.contacts
    )
    assert not result.separated.contacts and result.separated.gap_m > 0.02
    assert not result.clear.contacts and result.clear.gap_m > 0.01
    assert result.clear.start in control.frames


@cpu
@pytest.mark.cpu
def test_reject_mispaired_records_even_when_the_outcomes_survive(
    records: Records,
) -> None:
    from .snapshots import compare

    seated, offset, control = records
    i = next(i for i, row in enumerate(seated.contacts) if row)
    frames = seated.frames
    start = frames[i]
    for changed in (
        replace(start, support_m=(start.support_m[0], 0.001, start.support_m[2])),
        replace(start, block=replace(start.block, time_s=frames[i + 1].block.time_s)),
        replace(start, support_m=(0.43, 0.0, 1.75)),
        replace(start, input_m_s=frames[i + 1].input_m_s),
        replace(
            start, block=replace(start.block, tension_n=frames[i + 1].block.tension_n)
        ),
    ):
        altered = frames[:i] + (changed,) + frames[i + 1 :]
        with pytest.raises(ValueError):
            compare(replace(seated, frames=altered), offset, control)
    with pytest.raises(ValueError):
        compare(replace(seated, frames=(frames[1],) + frames[1:]), offset, control)
    with pytest.raises(ValueError):
        compare(seated, replace(offset, frames=control.frames), control)
    with pytest.raises(ValueError):
        compare(seated, replace(offset, line_z_n=control.line_z_n), control)
    with pytest.raises(ValueError):
        compare(seated, replace(offset, contacts=offset.contacts[:-1]), control)
    with pytest.raises(ValueError):
        compare(seated, offset, replace(control, clearances=offset.clearances))


@cpu
@pytest.mark.cpu
def test_reject_wrong_witness_and_lost_or_delayed_reaction(records: Records) -> None:
    from .snapshots import compare

    seated, offset, control = records
    i = next(i for i, row in enumerate(seated.contacts) if row)
    c, *rest = seated.contacts[i]
    for change in ((), (replace(c, band="Band0"), *rest)):
        altered = seated.contacts[:i] + (change,) + seated.contacts[i + 1 :]
        broken = replace(seated, contacts=altered)
        assert broken.outcome == "partial"
        with pytest.raises(ValueError):
            compare(broken, offset, control)
    with pytest.raises(ValueError):
        compare(replace(seated, contacts=((),) + seated.contacts[:-1]), offset, control)

    j = next(i for i, row in enumerate(offset.contacts) if row)
    point, other = offset.contacts[j]
    x, _, z = point.position_m
    # Moving both points inwards preserves the resultant and moment to
    # within tolerance, but moves both witnesses off their bevels.
    moved = tuple(
        replace(c, position_m=(x, c.position_m[1] * 0.9, z)) for c in (point, other)
    )
    rows = offset.contacts[:j] + (moved,) + offset.contacts[j + 1 :]
    with pytest.raises(ValueError, match="bevel"):
        compare(seated, replace(offset, contacts=rows), control)
    for wrong in (
        replace(point, speed_m_s=-point.speed_m_s),
        replace(point, normal=(0, 0, 1)),
        replace(point, surface="Left"),
        replace(point, solid="Band1"),
        replace(point, position_m=(x, 0.239, z)),
    ):
        rows = offset.contacts[:j] + ((wrong, other),) + offset.contacts[j + 1 :]
        with pytest.raises(ValueError):
            compare(seated, replace(offset, contacts=rows), control)


@cpu
@pytest.mark.cpu
def test_pins_and_convex_solids_follow_the_measured_input(records: Records) -> None:
    from math import dist

    from .snapshots import compare

    result = compare(*records)
    for scene in (result.seat, result.strike, result.supported, result.clear):
        b = scene.start.block
        assert dist(scene.eye_m, scene.start.support_m) == pytest.approx(
            b.span_m, abs=1e-6
        )
        assert dist(scene.eye_m, b.position_m) == pytest.approx(0.200, abs=1e-6)
        parts = dict(scene.solids)
        assert len(parts) == 12
        assert max(p[2] for p in parts["Seat"]) == pytest.approx(0.147)
        assert min(p[0] for p in parts["Right"]) == pytest.approx(0.800)
        assert max(p[2] for p in parts["Right"]) == pytest.approx(0.567)
        assert len(parts["Casting"]) == len(parts["Band0"]) == len(parts["Band1"]) == 16
        for i in range(2):
            for j in range(2):
                assert len(parts[f"Rivet{i}_{j}"]) == 64


@cpu
@pytest.mark.cpu
def test_draw_twice_without_simulation_or_changing_the_records(
    records: Records, monkeypatch: pytest.MonkeyPatch
) -> None:
    from xml.etree import ElementTree as ET

    import newton

    from .snapshots import compare
    from .view import draw

    before = hash(records)
    result = compare(*records)
    snapshot_hash = hash(result)

    def unexpected(*args: object, **kwargs: object) -> None:
        pytest.fail("The drawing must not create or step a solver")

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", unexpected)
    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "__init__", unexpected)
    svg = draw(result)
    assert draw(result) == svg
    assert (hash(records), hash(result)) == (before, snapshot_hash)
    root = ET.fromstring(svg)
    assert root.tag == "{http://www.w3.org/2000/svg}svg"
    desc = root.findtext("{*}desc")
    assert desc and "Band1" in desc and "right guide" in desc
    assert "6.058 s" in desc and "7.342 s" in desc
    assert ("6.056 s" if len(records[0].frames) == 4251 else "6.057 s") in desc


@cpu
@pytest.mark.cpu
def test_visible_labels_distinguish_step_forces_means_and_an_unloaded_point(
    records: Records,
) -> None:
    from statistics import fmean
    from xml.etree import ElementTree as ET

    from .snapshots import compare
    from .view import draw

    seated, offset, control = records
    svg = ET.fromstring(draw(compare(*records)))
    text = " ".join(t.text or "" for t in svg.iterfind(".//{*}text"))
    dt = seated.frames[1].block.time_s
    tail = round(0.5 / dt)
    assert "8.0–8.5 s means" in text
    assert f"Seat {fmean(seated.seat_z_n[-tail:]):.2f} N" in text
    assert f"line {fmean(seated.line_z_n[-tail:]):.2f} N" in text
    for trial, loads in ((seated, seated.seat_z_n), (offset, offset.normal_n)):
        i = next(i for i, load in enumerate(loads) if load > 0)
        load = sum(c.normal_n * c.normal[2] for c in trial.contacts[i])
        assert f"Receiver  {load:.2f} N" in text
        assert f"Line  {trial.line_z_n[i]:.2f} N" in text
        assert f"Reported at {(i + 1) * dt:.3f} s" in text
    last = max(i for i, rows in enumerate(offset.contacts) if rows)
    assert f"{last * dt:.3f} s   ·   candidate only, 0 N" in text
    assert "Centred control" in text and "No contact at any input" in text
    assert "Support" in text and "Eye" in text and "200 mm" in text
    assert not any(control.contacts)


@cpu
@pytest.mark.cpu
def test_splitting_one_force_does_not_create_two_contact_points(
    records: Records,
) -> None:
    from .snapshots import compare

    seated, offset, control = records
    i = next(i for i, row in enumerate(offset.contacts) if row)
    point, other = offset.contacts[i]
    half = replace(point, normal_n=point.normal_n / 2)
    altered = offset.contacts[:i] + ((half, half, other),) + offset.contacts[i + 1 :]
    broken = replace(offset, contacts=altered)
    assert broken.normal_n == offset.normal_n
    with pytest.raises(ValueError, match="Duplicate"):
        compare(seated, broken, control)
