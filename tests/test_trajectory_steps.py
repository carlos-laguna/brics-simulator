"""Absolute row order is independent of agreement between the two operands."""

from collections.abc import Callable
from dataclasses import replace
from typing import Any

import pytest

from brics.actuation_probe import compare_actuation_trajectories
from brics.contact_probe import compare_contact_trajectories
from brics.safety_probe import compare_safety_trajectories
from brics.wind_probe import compare_wind_trajectories
from tests.test_actuation_probe import samples as actuation_samples
from tests.test_contact_probe import samples as contact_samples
from tests.test_safety_probe import samples as safety_samples
from tests.test_wind_probe import samples as wind_samples

type Episode = tuple[list[Any], Callable[..., Any], str]


def _at_step(row: Any, step: int) -> Any:
    # Construct plain rows on a 2 ms grid. A held request need not change.
    end = step * 0.002
    stage = (step - 1) * 0.002 if step else None
    if hasattr(row, "contact"):
        return replace(row, contact=_at_step(row.contact, step), native_time_s=end)
    if hasattr(row, "wind"):
        return replace(
            row,
            wind=_at_step(row.wind, step),
            contact_time_s=stage,
            native_contact_time_s=stage,
        )
    if hasattr(row, "actuation"):
        return replace(
            row,
            actuation=_at_step(row.actuation, step),
            wind_time_s=stage,
            native_wind_time_s=stage,
            application_point_time_s=stage,
        )
    return replace(
        row,
        step_index=step,
        time_s=end,
        command_time_s=stage,
        actuator_time_s=stage,
        tension_time_s=stage,
    )


@pytest.fixture(
    params=[
        (actuation_samples, compare_actuation_trajectories, "step_index"),
        (wind_samples, compare_wind_trajectories, "actuation.step_index"),
        (contact_samples, compare_contact_trajectories, "wind.actuation.step_index"),
        (
            safety_samples,
            compare_safety_trajectories,
            "contact.wind.actuation.step_index",
        ),
    ],
    ids=["actuation", "wind", "contact", "safety"],
)
def episode(request: pytest.FixtureRequest) -> Episode:
    make, compare, path = request.param
    initial, later = make()
    return [initial, *(_at_step(later, i) for i in range(1, 10))], compare, path


@pytest.mark.parametrize("side", ["reference", "candidate", "both"])
@pytest.mark.parametrize(
    "steps",
    [(0, 0), (7, 7, 8), (0, 1, 1), (6, 7, 7, 8), (7, 9), (9, 8, 7), (7, 9, 8)],
)
def test_gaps_duplicates_and_reversals_in_whole_rows_are_invalid(
    episode: Episode,
    steps: tuple[int, ...],
    side: str,
) -> None:
    rows, compare, _ = episode
    broken = [rows[i] for i in steps]
    good = rows[: len(steps)]
    with pytest.raises(ValueError, match="step_index"):
        compare(
            good if side == "candidate" else broken,
            good if side == "reference" else broken,
        )


def test_negative_origin_is_invalid_even_on_a_singleton(
    episode: Episode,
) -> None:
    rows, compare, _ = episode
    bad = [_at_step(rows[1], -1)]
    with pytest.raises(ValueError, match="step_index"):
        compare(bad, bad)


def test_full_partial_and_shifted_sequences_preserve_absolute_steps(
    episode: Episode,
) -> None:
    rows, compare, path = episode
    for valid in (rows, rows[:1], rows[7:], rows[-1:]):
        assert compare(valid, valid).identical
    with pytest.raises(ValueError):
        compare([], [])
    with pytest.raises(ValueError):
        compare(rows, rows[:-1])
    report = compare(rows[7:9], rows[8:])
    assert report.sample_count == 2
    assert report.discrete_difference_count == 2
    difference = report.first_divergence
    assert difference.field == path
    if path == "step_index":
        assert (difference.reference_step_index, difference.candidate_step_index) == (
            7,
            8,
        )
        assert (
            difference.reference_command_time_s,
            difference.candidate_command_time_s,
        ) == (0.012, 0.014)
    else:
        assert difference.reference_sample == rows[7]
        assert difference.candidate_sample == rows[8]
