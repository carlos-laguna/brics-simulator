"""Controlled destination histories, independent of exact replay and restoration."""

from dataclasses import replace
from typing import Any

import pytest

from brics.contact_probe import ContactProbeConfig, run_contact_probe
from brics.examples.contact import _ContactScene, contact_reference
from brics.examples.wind import RectangularGust


@pytest.mark.parametrize("pulse", [False, True], ids=["identical", "phase-only"])
def test_repeated_effective_input_does_not_establish_physical_divergence(
    simulation_device: str, pulse: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    base = contact_reference(device=simulation_device, steps=3)
    wind = replace(
        base.wind,
        baseline_force_x_world_n=0 if pulse else 0.05,
        gust=RectangularGust(0, 3, 0.05) if pulse else None,
    )
    config = replace(base, wind=wind)
    # Observe the live destination and then call the real restore.
    restore = _ContactScene.restore_contact
    seen = []

    def observe(scene: _ContactScene, snapshot: Any) -> None:
        assert scene.config == wind.actuation and scene.wind_config == wind
        seen.append(scene.contact_sample)
        restore(scene, snapshot)
        assert scene.contact_sample == snapshot.sample

    monkeypatch.setattr(_ContactScene, "restore_contact", observe)
    report = run_contact_probe(ContactProbeConfig(config, 2, "divergent"))
    assert report.passed and report.replay.identical and report.restore.identical
    assert report.restored_samples == report.reference_samples[2:]
    (target,) = seen
    assert (
        target.wind.native_wind_force_world_n
        == report.reference_samples[3].wind.native_wind_force_world_n
    )
    evidence = report.restoration_evidence
    assert evidence is not None and evidence.physical_divergence == "unexercised"
    matched = evidence.matched
    assert matched is not None and matched.sample_count == 4
    assert matched.identical_rows == (1 if pulse else 4)
    native = matched.quantities["native_wind_force_world_n"]
    assert native.compared_rows == 3 and native.first_difference is None
    assert matched.quantities["position_world_m"].first_difference is None
    phase = matched.quantities["wind_phase"].first_difference
    if pulse:
        assert phase is not None and phase.reference_step == phase.destination_step == 1
        assert phase.reference == "gust" and phase.destination == "constant"
    else:
        assert phase is None
    # Same history, different ages. The later endpoint is still overwritten.
    difference = evidence.before_restore.quantities["position_world_m"].first_difference
    assert difference is not None
    assert (difference.reference_step, difference.destination_step) == (2, 3)
    assert (
        difference.reference
        == report.reference_samples[2].wind.actuation.position_world_m
    )
    assert difference.destination == target.wind.actuation.position_world_m


def test_earlier_motion_and_candidate_are_distinct_from_loading_at_restore() -> None:
    # Constructed comparison control. Identical final rows hide a past difference.
    from brics.restoration import _measure_restoration
    from tests.test_contact_probe import samples

    initial, loaded = samples()
    assert loaded.contacts
    point = replace(
        loaded.contacts[0], normal_force_n=0, force_on_payload_world_n=(0, 0, 0)
    )
    empty = replace(loaded, contacts=())
    changed = replace(
        loaded,
        wind=replace(
            loaded.wind,
            actuation=replace(loaded.wind.actuation, velocity_world_m_s=(0.1, 0, 0)),
        ),
        contacts=(point,),
    )
    last = replace(
        empty,
        wind=replace(
            empty.wind,
            actuation=replace(empty.wind.actuation, step_index=2, time_s=0.004),
        ),
    )
    result = _measure_restoration(
        [initial, empty, last], last, [initial, changed, last]
    )
    assert result.physical_divergence == "observed"
    assert result.matched is not None and result.matched.identical_rows == 2
    q = result.matched.quantities
    assert q["velocity_world_m_s"].first_difference.reference_step == 1
    assert q["contacts"].first_difference.destination == (point,)
    assert q["active_surfaces"].first_difference.destination == ("seat",)
    assert q["loaded_surfaces"].first_difference is None
    assert q["open_contact_events"].first_difference is None
    assert result.before_restore.identical_rows == 1
    assert (
        result.before_restore.quantities["velocity_world_m_s"].first_difference is None
    )

    # Missing contact is not an empty stage or evidence of unloading.
    missing = _measure_restoration([initial, empty], initial, [initial, empty])
    q = missing.before_restore.quantities
    assert q["contacts"].compared_rows == 0
    assert q["contacts"].first_difference is None
    change = q["contacts"].first_availability_difference
    assert change.reference is None and change.destination == ()
    assert q["loaded_surfaces"].first_difference is None


def test_later_unavailable_or_invalid_data_cannot_hide_behind_a_difference() -> None:
    from brics.restoration import _measure_restoration
    from tests.test_contact_probe import samples

    initial, loaded = samples()
    bad = replace(loaded, seating_dwell_s=float("nan"))
    with pytest.raises(ValueError, match="Non-finite"):
        _measure_restoration(
            [initial, loaded], loaded, [replace(initial, phase="other"), bad]
        )
    with pytest.raises(ValueError, match="absolute"):
        _measure_restoration([initial, loaded], loaded, [initial, initial])


def test_zone_events_and_bounds_are_measured_independently_of_current_motion(
    simulation_device: str,
) -> None:
    from brics.examples.safety import safety_reference
    from brics.safety import BoxGeometry, ExclusionZone
    from brics.safety_probe import SafetyProbeConfig, run_safety_probe

    base = safety_reference("zone", device=simulation_device, steps=5)
    edge = ExclusionZone(
        "edge", BoxGeometry((0.06000000074505806, 0, -1), (0.01, 0.1, 0.1))
    )
    config = replace(base, zones=(edge,))
    report = run_safety_probe(SafetyProbeConfig(config, 2, "divergent"))
    assert report.passed and report.restored_samples == report.reference_samples[2:]
    assert not report.checkpoint["divergent_history"]["endpoint"]["events"]
    evidence = report.restoration_evidence
    assert evidence is not None and evidence.physical_divergence == "observed"
    assert evidence.matched is not None and evidence.matched.sample_count == 6
    q = evidence.matched.quantities
    assert q["zone:edge.violated"].first_difference.reference_step == 1
    assert q["zone:edge.open_events"].first_difference.destination == ()
    assert (
        q["zone:edge.events"].first_difference.reference
        == report.reference_samples[1].events
    )
    minimum = q["zone:edge.minimum"].first_difference
    assert minimum.reference.value < 0 < minimum.destination.value
    assert minimum.reference.geometry is not None
    assert q["zone:edge.exposure"].first_difference.reference_step == 2
    assert q["landing-normal.minimum"].compared_rows == 0
    assert q["landing-normal.exposure"].compared_rows == 0
    before = evidence.before_restore.quantities
    exposure = before["zone:edge.exposure"].first_difference
    assert (exposure.reference_step, exposure.destination_step) == (2, 5)
    assert exposure.reference.sampled_s == 0.002
    assert exposure.destination.sampled_s == 0
    assert exposure.reference.unresolved_duration_s == 0.004
    assert exposure.destination.unresolved_duration_s == 0.010
    assert before["zone:edge.complete"].first_difference is None


def test_fresh_and_final_safety_captures_do_not_imply_future_dynamics(
    simulation_device: str,
) -> None:
    from brics.examples.safety import safety_reference
    from brics.safety_probe import SafetyProbeConfig, run_safety_probe

    empty = run_safety_probe(
        SafetyProbeConfig(safety_reference(device=simulation_device, steps=0), 0)
    )
    assert empty.passed and empty.checkpoint["divergent_history"] is None
    fresh = empty.restoration_evidence
    assert fresh is not None and fresh.physical_divergence == "not-requested"
    assert fresh.matched is None
    assert fresh.before_restore.quantities["contacts"].compared_rows == 0

    one = safety_reference(device=simulation_device, time_step_s=0.001, steps=1)
    report = run_safety_probe(SafetyProbeConfig(one, 1, "divergent"))
    assert report.passed and report.restore.sample_count == 1
    assert report.restored_samples == (report.reference_samples[1],)
    assert report.restoration_evidence.physical_divergence == "observed"
    assert (
        report.restoration_evidence.before_restore.quantities[
            "loaded_surfaces"
        ].first_difference
        is None
    )


def test_constructed_evaluator_memory_can_differ_with_identical_current_flags() -> None:
    from brics.restoration import _measure_restoration
    from tests.test_safety_probe import samples

    initial, last = samples()
    zone = next(a for a in last.assessments if a.hazard_id == "zone:side")
    stale = replace(
        zone,
        violated=True,
        minimum=replace(zone.minimum, value=-0.01),
        exposure=replace(zone.exposure, sampled_s=0.002),
    )
    changed = replace(
        last, assessments=tuple(stale if a == zone else a for a in last.assessments)
    )
    result = _measure_restoration([initial, last], last, [initial, changed])
    assert result.physical_divergence == "unexercised"
    for comparison in (result.matched, result.before_restore):
        q = comparison.quantities
        assert q["zone:side.violated"].first_difference.destination is True
        assert q["zone:side.minimum"].first_difference.destination.value == -0.01
        assert q["zone:side.exposure"].first_difference.destination.sampled_s == 0.002
        assert q["zone:side.open_events"].first_difference is None
        assert q["seat_permission"].first_difference is None
