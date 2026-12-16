"""Exact public S0 comparisons include variable records and all prefix history."""

from dataclasses import fields, replace
from typing import Any

import pytest

from brics._placement_safety import evaluate_boundary
from brics.examples.safety import safety_reference
from brics.safety import SafetySample
from brics.safety_probe import SafetyProbeConfig, compare_safety_trajectories
from tests.test_safety_evaluator import geometry, row


def samples() -> list[SafetySample]:
    config = safety_reference(steps=1)
    first = evaluate_boundary(config, geometry(), row(0), 0)
    return [first, evaluate_boundary(config, geometry(), row(1), 0.002, first)]


@pytest.mark.parametrize("name", [f.name for f in fields(SafetySample)])
def test_all_safety_fields_and_history_participate_in_comparison(name: str) -> None:
    rows = _history()
    last = rows[-1]
    # Change exactly one observation while preserving its declared structure.
    changes: dict[str, Any] = {
        "contact": replace(last.contact, seating_dwell_s=1),
        "native_time_s": last.native_time_s + 0.001,
        "payload_geometry": replace(last.payload_geometry, centre_world_m=(1, 0, 0)),
        "rigging_start_world_m": (1, 0, 0),
        "rigging_end_world_m": (0, 1, 0),
        "phase": "approach",
        "seat_permission": not last.seat_permission,
        "swing": replace(last.swing, polar_angle_rad=0.1),
        "margins": last.margins[:-1],
        "landings": last.landings[:-1],
        "events": last.events[:-1],
        "sweeps": last.sweeps[:-1],
        "assessments": last.assessments[:-1],
        "execution_status": "running",
        "version": "different",
    }
    candidate = [*rows[:-1], replace(last, **{name: changes[name]})]
    result = compare_safety_trajectories(rows, candidate)
    assert not result.identical
    assert name in result.first_divergence.field


@pytest.mark.parametrize("side", [0, 1])
@pytest.mark.parametrize("location", ["margin", "exposure", "minimum", "swing"])
def test_later_nonfinite_values_rejected_even_in_unmatched_records(
    side: int, location: str
) -> None:
    left, right = samples(), samples()
    target = (left, right)[side]
    last = target[-1]
    if location == "margin":
        last = replace(
            last, margins=(*last.margins, replace(last.margins[0], value=float("nan")))
        )
    elif location == "swing":
        last = replace(last, swing=replace(last.swing, polar_angle_rad=float("inf")))
    else:
        assessment = last.assessments[0]
        if location == "exposure":
            assessment = replace(
                assessment,
                exposure=replace(assessment.exposure, sampled_s=float("nan")),
            )
        else:
            assessment = replace(
                assessment, minimum=replace(assessment.minimum, value=float("inf"))
            )
        last = replace(last, assessments=(*last.assessments, assessment))
    target[-1] = last
    with pytest.raises(ValueError, match="Non-finite"):
        compare_safety_trajectories(left, right)


def test_comparison_empty_unmatched_overflow_and_zero_final_capture() -> None:
    rows = samples()
    assert compare_safety_trajectories(rows, rows).identical
    assert not compare_safety_trajectories(
        rows, [rows[0], replace(rows[1], margins=())]
    ).identical
    with pytest.raises(ValueError):
        compare_safety_trajectories([], [])
    with pytest.raises(ValueError, match="difference"):
        compare_safety_trajectories(
            [replace(rows[-1], native_time_s=1e308)],
            [replace(rows[-1], native_time_s=-1e308)],
        )
    for k in (0, 1):
        assert SafetyProbeConfig(safety_reference(steps=1), k).snapshot_step == k
    with pytest.raises(ValueError):
        SafetyProbeConfig(safety_reference(steps=1), 2)
    with pytest.raises(TypeError):
        SafetyProbeConfig(safety_reference(steps=1), True)


def test_zero_budget_allows_fresh_probe_but_cannot_have_divergent_history() -> None:
    config = safety_reference(steps=0)
    assert SafetyProbeConfig(config, 0).destination == "fresh"
    with pytest.raises(ValueError, match="divergent.*at least one"):
        SafetyProbeConfig(config, 0, "divergent")


def _history() -> list[SafetySample]:
    """Construct one landing and carry its witnesses into a later empty stage."""
    from tests.test_contact_probe import samples as contact_samples

    points = contact_samples()[-1].contacts
    assert points
    point = replace(
        points[0],
        relative_normal_velocity_m_s=-0.08,
        relative_velocity_world_m_s=(0, 0, -0.08),
        payload_point_velocity_world_m_s=(0, 0, -0.08),
    )
    config = safety_reference("zone", steps=2)
    initial = evaluate_boundary(config, geometry(), row(0), 0)
    loaded = evaluate_boundary(
        config, geometry(), replace(row(1), contacts=(point,)), 0.002, initial
    )
    last = evaluate_boundary(config, geometry(), row(2), 0.004, loaded)
    return [initial, loaded, last]


@pytest.mark.parametrize(
    ("collection", "field"),
    [
        ("margins", "available"),
        ("margins", "applicable"),
        ("margins", "violating"),
        ("margins", "policy_changed"),
        ("landings", "permitted"),
        ("landings", "index"),
        ("landings", "normal_witness_native_index"),
        ("landings", "tangential_witness_native_index"),
        ("events", "is_open"),
        ("events", "event_index"),
        ("events", "landing_index"),
        ("assessments", "violated"),
        ("assessments", "applicable"),
        ("assessments", "complete"),
        ("assessments", "event_count"),
    ],
)
def test_boolean_and_integer_fields_in_retained_assessments(
    collection: str, field: str
) -> None:
    rows = _history()
    last = rows[-1]
    records = getattr(last, collection)
    index = next(i for i, r in enumerate(records) if getattr(r, field) is not None)
    value = getattr(records[index], field)
    assert type(value) in (bool, int)
    wrong = int(value) if type(value) is bool else float(value)
    changed = replace(records[index], **{field: wrong})
    bad = replace(
        last, **{collection: (*records[:index], changed, *records[index + 1 :])}
    )
    with pytest.raises(TypeError, match=field):
        compare_safety_trajectories([bad], [bad])


def test_an_earlier_minimum_remains_observable_after_the_event_closes() -> None:
    rows = _history()
    last = rows[-1]
    event = last.events[0]
    assert not event.is_open and event.minimum.violating is True
    assert event.minimum.reporting_time_s < last.contact.wind.actuation.time_s
    assert last.contact.contacts == ()
    for flag in (False, 1):
        altered = replace(event, minimum=replace(event.minimum, violating=flag))
        changed = replace(last, events=(altered, *last.events[1:]))
        assert changed.contact == last.contact
        if flag is False:
            result = compare_safety_trajectories([last], [changed])
            assert result.first_divergence.field == "events[0].minimum.violating"
            assert result.discrete_difference_count == 1
        else:
            with pytest.raises(TypeError, match=r"events\[0\].minimum.violating"):
                compare_safety_trajectories([changed], [changed])
    bad = replace(last, margins=(*last.margins, replace(last.margins[0], available=1)))
    for a, b in [(bad, last), (last, bad)]:
        with pytest.raises(TypeError, match="available"):
            compare_safety_trajectories([a], [b])
