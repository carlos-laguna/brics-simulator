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
    rows = samples()
    value = getattr(rows[-1], name)
    # Deliberately malformed plain records are comparison differences, not engine
    # fixtures. Valid restored continuation is covered by the actual-engine tests.
    changed: Any = not value if isinstance(value, bool) else "different"
    candidate = [rows[0], replace(rows[-1], **{name: changed})]
    if name == "contact":
        candidate[-1] = replace(
            rows[-1], contact=replace(rows[-1].contact, seating_dwell_s=1)
        )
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
