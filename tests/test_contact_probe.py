"""Finite comparison of variable contact records, geometry and event history."""

from dataclasses import fields, replace
from typing import Any

import pytest

from brics.contact_probe import ContactProbeConfig, compare_contact_trajectories
from brics.examples.contact import (
    ContactPoint,
    ContactSample,
    GeometryGap,
    contact_reference,
)
from tests.test_wind_probe import samples as wind_samples


def samples() -> list[ContactSample]:
    a, b = wind_samples()
    c = ContactPoint(
        "seat",
        ("fixture", "payload"),
        ("seat", "box"),
        (0, 2),
        (0, 5),
        0,
        (1,),
        (0, 0, -1.05),
        (0, 0, 1, 1, 0, 0, 0, 1, 0),
        (0, 0, 1),
        -0.0001,
        True,
        2.0,
        (0, 0, 2),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0.004),
        (0, 0, -1),
        (0, 0, -0.02),
        (0, 0, 0),
        (0, 0, -0.02),
        -0.02,
        0.0,
    )
    return [
        ContactSample(a, (GeometryGap("seat", 0.02),)),
        ContactSample(b, (GeometryGap("seat", -0.0001),), (c,), 0.0, 0.0, 0.002),
    ]


@pytest.mark.parametrize("field_name", [f.name for f in fields(ContactPoint)])
def test_every_raw_contact_quantity_is_compared(field_name: str) -> None:
    rows = samples()
    c = rows[-1].contacts[0]
    value = getattr(c, field_name)
    changed: Any = (
        not value
        if isinstance(value, bool)
        else value + 1
        if isinstance(value, (int, float))
        else "different"
        if isinstance(value, str)
        else (*value[:-1], "different" if isinstance(value[-1], str) else value[-1] + 1)
    )
    actual = [
        rows[0],
        replace(rows[-1], contacts=(replace(c, **{field_name: changed}),)),
    ]
    report = compare_contact_trajectories(rows, actual)
    assert not report.identical
    assert field_name in report.first_divergence.field


@pytest.mark.parametrize("side", [0, 1])
@pytest.mark.parametrize("location", ["contact", "geometry", "dwell", "wind"])
def test_nonfinite_later_nested_values_fail_even_with_different_contact_counts(
    side: int, location: str
) -> None:
    original = samples()
    candidate = list(original)
    target = original if side == 0 else candidate
    row = target[-1]
    if location == "contact":
        row = replace(
            row, contacts=(replace(row.contacts[0], normal_force_n=float("nan")),) * 2
        )
    elif location == "geometry":
        row = replace(row, geometry=(GeometryGap("seat", float("inf")),))
    elif location == "dwell":
        row = replace(row, seating_dwell_s=float("nan"))
    else:
        row = replace(
            row, wind=replace(row.wind, native_wind_force_world_n=(0, 0, float("inf")))
        )
    target[-1] = row
    with pytest.raises(ValueError, match="Non-finite"):
        compare_contact_trajectories(original, candidate)


def test_available_empty_unavailable_and_finite_subtraction_overflow_differ() -> None:
    rows = samples()
    for contacts in (None, (), rows[-1].contacts * 2):
        assert not compare_contact_trajectories(
            rows, [rows[0], replace(rows[-1], contacts=contacts)]
        ).identical
    with pytest.raises(ValueError, match="difference"):
        compare_contact_trajectories(
            [replace(rows[-1], seating_dwell_s=1e308)],
            [replace(rows[-1], seating_dwell_s=-1e308)],
        )
    assert compare_contact_trajectories(rows, rows).identical
    with pytest.raises(ValueError):
        compare_contact_trajectories([], [])


def test_probe_validation_keeps_original_budget_and_exact_destination() -> None:
    c = contact_reference("rim", steps=20)
    assert ContactProbeConfig(c, 0, "divergent").scene == c
    with pytest.raises(ValueError):
        ContactProbeConfig(c, 20)
    with pytest.raises(TypeError):
        ContactProbeConfig(c, True)
    with pytest.raises(ValueError):
        ContactProbeConfig(c, 5, "bad")  # type: ignore[arg-type]


def test_missing_contacts_keep_declaration_order_and_all_unpaired_leaves() -> None:
    loaded = samples()[-1]
    empty = replace(loaded, contacts=())
    missing = replace(loaded, contacts=None)
    forward = compare_contact_trajectories([missing], [empty])
    backward = compare_contact_trajectories([empty], [missing])
    assert forward.first_divergence.field == "contacts"
    assert backward.first_divergence.field == "contacts.count"
    assert forward.discrete_difference_count == backward.discrete_difference_count == 2
    # One count plus 23 point fields (scalars or counts), four pairs, one
    # constraint row, nine frame components and ten three-vectors.
    for a, b in ((loaded, empty), (empty, loaded)):
        result = compare_contact_trajectories([a], [b])
        assert result.discrete_difference_count == 72
        assert "contacts[0].normal_force_n" not in result.max_abs_differences
    assert loaded.contacts
    original = loaded.contacts[0]
    second = replace(original, normal_force_n=0, native_index=1)
    a = replace(loaded, contacts=(original, second))
    b = replace(loaded, contacts=(second, original))
    report = compare_contact_trajectories([a], [b])
    assert report.first_divergence.field == "contacts[0].native_index"
    assert report.discrete_difference_count == 2
    for i in range(2):
        assert report.max_abs_differences[f"contacts[{i}].normal_force_n"] == 2
