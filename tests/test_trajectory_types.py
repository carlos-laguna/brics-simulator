"""Constructed sample comparisons. Deliberate mutations never enter a solver."""

from collections.abc import Callable
from dataclasses import replace
from typing import Any

import pytest

from brics.actuation_probe import compare_actuation_trajectories
from brics.contact_probe import compare_contact_trajectories
from brics.examples.contact import ContactEvent
from brics.safety_probe import compare_safety_trajectories
from brics.wind_probe import compare_wind_trajectories
from tests.test_actuation_probe import samples as actuation_samples
from tests.test_contact_probe import samples as contact_samples
from tests.test_safety_probe import samples as safety_samples
from tests.test_wind_probe import samples as wind_samples


def _reject_both_ways(
    compare: Callable[..., Any], good: list[Any], bad: list[Any], field: str
) -> None:
    for left, right, side in (
        (good, bad, "candidate"),
        (bad, good, "reference"),
        (bad, bad, "reference"),
    ):
        with pytest.raises(TypeError, match=rf"{side}.*{field}"):
            compare(left, right)


@pytest.mark.parametrize("value", [1, 1.0, 0, -0.0, 2, "True"])
def test_numbers_cannot_replace_flags_on_either_side(value: Any) -> None:
    a = actuation_samples()[-1]
    w = wind_samples()[-1]
    c = contact_samples()[-1]
    assert c.contacts
    p = c.contacts[0]
    s = safety_samples()[-1]
    assert a.speed_limited is w.actuation.speed_limited is True
    assert p.constraint_active is s.seat_permission is True
    flag = value != 0
    for name in ("speed_limited", "effort_saturated"):
        good = replace(a, **{name: flag})
        bad = replace(a, **{name: value})
        _reject_both_ways(compare_actuation_trajectories, [good], [bad], name)
        good_wind = replace(w, actuation=good)
        bad_wind = replace(w, actuation=bad)
        _reject_both_ways(compare_wind_trajectories, [good_wind], [bad_wind], name)
        good_contact = replace(c, wind=good_wind)
        bad_contact = replace(c, wind=bad_wind)
        _reject_both_ways(
            compare_contact_trajectories, [good_contact], [bad_contact], name
        )
        _reject_both_ways(
            compare_safety_trajectories,
            [replace(s, contact=good_contact)],
            [replace(s, contact=bad_contact)],
            name,
        )
    _reject_both_ways(
        compare_contact_trajectories,
        [replace(c, contacts=(replace(p, constraint_active=flag),))],
        [replace(c, contacts=(replace(p, constraint_active=value),))],
        "constraint_active",
    )
    _reject_both_ways(
        compare_safety_trajectories,
        [replace(s, seat_permission=flag)],
        [replace(s, seat_permission=value)],
        "seat_permission",
    )


@pytest.mark.parametrize("field", ["speed_limited", "effort_saturated"])
def test_optional_flags_preserve_absence_and_both_decisions(field: str) -> None:
    row = actuation_samples()[-1]
    for old, new in [(None, False), (True, False), (None, None)]:
        result = compare_actuation_trajectories(
            [replace(row, **{field: old})], [replace(row, **{field: new})]
        )
        assert result.identical == (old is new)
        assert result.discrete_difference_count == (0 if old is new else 1)
        if result.first_divergence:
            assert result.first_divergence.field == field
            assert result.first_divergence.reference is old
            assert result.first_divergence.candidate is new


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("position_world_m", (True, 0, 0)),
        ("position_world_m", (1, 2)),
        ("position_world_m", [1, 2, 3]),
        ("rotation_world_wxyz", (1, 0, 0)),
        ("geometry_state", 0),
        ("time_s", None),
        ("tension_n", False),
        ("request_step_index", 0.0),
        ("schedule_index", False),
    ],
)
def test_malformed_fields_after_an_earlier_difference(field: str, value: Any) -> None:
    rows = actuation_samples()
    bad = [replace(rows[0], line_length_m=1), replace(rows[1], **{field: value})]
    _reject_both_ways(compare_actuation_trajectories, rows, bad, field)


def test_wrong_record_and_tuple_types_are_rejected_before_field_access() -> None:
    contact = contact_samples()[-1]
    safety = safety_samples()[-1]
    wind = wind_samples()[-1]
    for compare, sample, invalid in (
        (compare_actuation_trajectories, wind.actuation, wind),
        (compare_wind_trajectories, wind, contact),
        (compare_contact_trajectories, contact, safety),
        (compare_safety_trajectories, safety, contact),
    ):
        with pytest.raises(TypeError, match="candidate"):
            compare([sample], [invalid])
    for field in (
        "contact",
        "payload_geometry",
        "swing",
        "margins",
        "events",
        "landings",
        "sweeps",
        "assessments",
    ):
        _reject_both_ways(
            compare_safety_trajectories,
            [safety],
            [replace(safety, **{field: "different"})],
            field,
        )
    _reject_both_ways(
        compare_wind_trajectories,
        [wind],
        [replace(wind, native_wind_force_world_n=(1, 0, False))],
        "native_wind_force_world_n",
    )


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("native_index", False),
        ("native_index", 0.0),
        ("constraint_rows", (True,)),
        ("body_ids", (0, 2.0)),
        ("geom_ids", (False, 5)),
        ("geom_names", ("box",)),
        ("constraint_active", 1),
        ("point_world_m", (0, False, 0)),
    ],
)
def test_unmatched_contact_points_are_checked(field: str, value: Any) -> None:
    c = contact_samples()[-1]
    assert c.contacts
    extra = replace(c.contacts[0], **{field: value})
    _reject_both_ways(
        compare_contact_trajectories,
        [c],
        [replace(c, contacts=(*c.contacts, extra))],
        rf"contacts\[1\].{field}",
    )


def test_contact_history_keeps_point_types_and_open_status() -> None:
    c = contact_samples()[-1]
    assert c.contacts
    point = c.contacts[0]
    event = ContactEvent(
        0, "seat", (None, 0), 0, None, True, 0.002, (0, 0, 0.004), 0.004, 2, 2, (point,)
    )
    good = replace(c, events=(event,))
    for name, value in [
        ("is_open", 1),
        ("event_index", False),
        ("onset_bracket_s", (None, False)),
        ("first_points", (replace(point, constraint_active=1),)),
    ]:
        bad = replace(c, events=(replace(event, **{name: value}),))
        _reject_both_ways(compare_contact_trajectories, [good], [bad], name)
    closed = replace(c, events=(replace(event, is_open=False),))
    report = compare_contact_trajectories([good], [closed])
    assert report.first_divergence.field == "events[0].is_open"
    assert not report.transition_brackets_match


@pytest.mark.parametrize("safety", [False, True])
def test_integer_measurements_and_point_ids_have_different_diagnostics(
    safety: bool,
) -> None:
    c = contact_samples()[-1]
    assert c.contacts
    pt = replace(c.contacts[0], normal_force_n=2)
    left = replace(c, contacts=(pt,))
    right = replace(c, contacts=(replace(pt, native_index=5, normal_force_n=7),))
    if safety:
        s = safety_samples()[-1]
        result = compare_safety_trajectories(
            [replace(s, contact=left)], [replace(s, contact=right)]
        )
        prefix = "contact.contacts[0]."
    else:
        result = compare_contact_trajectories([left], [right])
        prefix = "contacts[0]."
    assert result.first_divergence.field == prefix + "native_index"
    assert result.max_abs_differences[prefix + "normal_force_n"] == 5
    assert prefix + "native_index" not in result.max_abs_differences
    assert result.discrete_difference_count == 1


def test_mixed_subtraction_cannot_round_away_an_integer_difference() -> None:
    row = actuation_samples()[-1]
    left = replace(row, joint_position_m=2**53 + 1)
    for value in (2.0**53, 2.0**53 + 2):
        right = replace(row, joint_position_m=value)
        for a, b in ((left, right), (right, left)):
            report = compare_actuation_trajectories([a], [b])
            assert report.first_divergence.field == "joint_position_m"
            assert report.max_abs_differences["joint_position_m"] == 1


def test_out_of_range_integer_measurement_and_difference_are_value_errors() -> None:
    row = actuation_samples()[-1]
    huge = replace(row, tension_n=10**400)
    with pytest.raises(ValueError, match="tension_n"):
        compare_actuation_trajectories([huge], [huge])
    with pytest.raises(ValueError, match="difference"):
        compare_actuation_trajectories(
            [replace(row, tension_n=10**308)], [replace(row, tension_n=-(10**308))]
        )
