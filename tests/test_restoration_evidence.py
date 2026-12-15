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
    # Deliberately repeat the earlier private constant drive. The engine,
    # measurement, compatibility validation and restoration run unchanged.
    monkeypatch.setattr(
        "brics.examples.contact._diagnostic_force",
        lambda rows, magnitude_n: magnitude_n,
    )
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


@pytest.mark.parametrize("safety", [False, True], ids=["contact", "safety"])
@pytest.mark.parametrize("zero", [False, True], ids=["repeated-wind", "zero-wind"])
def test_private_drive_changes_applied_force_and_motion_before_rim_loading(
    simulation_device: str, safety: bool, zero: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    from brics.examples.safety import _SafetyScene
    from brics.safety import SafetyConfig
    from brics.safety_probe import SafetyProbeConfig, run_safety_probe

    base = contact_reference("rim", device=simulation_device, steps=401)
    wind = replace(
        base.wind,
        baseline_force_x_world_n=0 if zero or safety else 0.05,
        gust=RectangularGust(0, 401, 0.2) if safety and not zero else None,
    )
    config = replace(base, wind=wind, initial_floor_gap_m=0.030)
    cls = _SafetyScene if safety else _ContactScene
    kind = "safety" if safety else "contact"
    advance = getattr(cls, "advance_" + kind)
    restore = getattr(cls, "restore_" + kind)
    histories = {}
    seen = []

    def observe(scene: Any, steps: int) -> list[Any]:
        rows = advance(scene, steps)
        histories[scene] = tuple(rows)
        return rows

    def before(scene: Any, snapshot: Any) -> None:
        assert scene.config == wind.actuation and scene.wind_config == wind
        prior = histories[scene]
        assert prior[-1] == getattr(scene, kind + "_sample")
        seen.append(prior)
        restore(scene, snapshot)
        assert getattr(scene, kind + "_sample") == snapshot.sample

    monkeypatch.setattr(cls, "advance_" + kind, observe)
    monkeypatch.setattr(cls, "restore_" + kind, before)
    report = (
        run_safety_probe(SafetyProbeConfig(SafetyConfig(config), 400, "divergent"))
        if safety
        else run_contact_probe(ContactProbeConfig(config, 400, "divergent"))
    )
    (destination,) = seen
    reference = report.reference_samples
    assert report.passed and report.replay_samples == reference
    assert report.restored_samples == reference[400:]
    assert (len(reference), len(destination), len(report.restored_samples)) == (
        402,
        401,
        2,
    )
    assert destination[0] == reference[0]
    evidence = report.restoration_evidence
    assert evidence is not None and evidence.matched is not None
    assert evidence.physical_divergence == "observed"
    assert evidence.matched.identical_rows == 1
    force = 0.2 if safety else 0.05
    for i, (left, right) in enumerate(
        zip(reference[1:401], destination[1:], strict=True), 1
    ):
        a, b = (left.contact, right.contact) if safety else (left, right)
        assert a.contact_time_s == b.contact_time_s == (i - 1) * 0.002
        assert a.contacts == b.contacts == () and a.events == b.events == ()
        assert a.wind.native_wind_force_world_n[0] == pytest.approx(
            0 if zero else force, abs=2e-8
        )
        assert b.wind.native_wind_force_world_n[0] == pytest.approx(
            force if zero else -force, abs=2e-8
        )
        assert a.wind.actuation.native_input_m_s == b.wind.actuation.native_input_m_s
        assert a.wind.actuation.position_world_m != b.wind.actuation.position_world_m
    for window, index in ((evidence.matched, 1), (evidence.before_restore, 400)):
        q = window.quantities
        assert q["native_wind_force_world_n"].first_difference.reference_step == index
        assert q["native_input_m_s"].first_difference is None
        assert q["position_world_m"].first_difference.destination_step == index
        assert q["loaded_surfaces"].first_difference is None
        assert q["open_contact_events"].first_difference is None


def test_drive_uses_effective_interval_inputs_and_restores_command_edges(
    simulation_device: str,
) -> None:
    from brics.examples.actuation import VelocityCommand

    base = contact_reference(device=simulation_device, steps=4, time_step_s=0.001)
    commands = (VelocityCommand(0, -0.17), VelocityCommand(2, 0.01))
    wind = replace(
        base.wind,
        actuation=replace(base.wind.actuation, commands=commands),
        baseline_force_x_world_n=0.05,
        gust=RectangularGust(0, 2, -0.05),
    )
    scene = replace(base, wind=wind)
    report = run_contact_probe(ContactProbeConfig(scene, 0, "divergent"))
    assert report.passed and report.reference_samples == report.restored_samples
    assert [
        x.wind.requested_wind_force_world_n[0] for x in report.restored_samples[1:]
    ] == [0, 0, 0.05, 0.05]
    assert report.restored_samples[3].wind.actuation.native_input_m_s == pytest.approx(
        0.01
    )
    evidence = report.restoration_evidence
    q = evidence.matched.quantities
    assert q["requested_velocity_z_world_m_s"].first_difference.reference == -0.17
    assert q["applied_velocity_z_world_m_s"].first_difference.reference == -0.05
    assert q["native_input_m_s"].first_difference.reference == -0.05000000074505806
    assert q["native_input_m_s"].first_difference.destination == -0.019999999552965164
    assert q["native_wind_force_world_n"].first_difference.reference == (0, 0, 0)
    assert q["native_wind_force_world_n"].first_difference.destination[0] < 0
    assert evidence.before_restore.quantities["native_input_m_s"].compared_rows == 0


@pytest.mark.parametrize(
    "source_loaded", [False, True], ids=["stale-seat", "loaded-seat"]
)
def test_positive_pair_and_open_event_are_distinct_from_an_unloaded_history(
    simulation_device: str,
    source_loaded: bool,
) -> None:
    from brics.examples.actuation import VelocityCommand

    base = contact_reference(device=simulation_device, steps=760)
    servo = replace(
        base.wind.actuation,
        commands=(
            *((VelocityCommand(0, -0.02),) if source_loaded else ()),
            VelocityCommand(755, 0.01),
        ),
    )
    config = replace(
        base,
        wind=replace(base.wind, actuation=servo, gust=RectangularGust(755, 3, 0.04)),
    )
    report = run_contact_probe(ContactProbeConfig(config, 755, "divergent"))
    assert report.passed and report.restored_samples == report.reference_samples[755:]
    assert report.restored_samples[1].wind.actuation.request_step_index == 755
    assert [r.wind.wind_phase for r in report.restored_samples] == [
        "before-gust",
        "gust",
        "gust",
        "gust",
        "after-gust",
        "after-gust",
    ]
    evidence = report.restoration_evidence
    assert evidence.matched.sample_count == 751
    for comparison in (evidence.matched, evidence.before_restore):
        q = comparison.quantities
        load = q["normal_loads_n"].first_difference
        events = q["open_contact_events"].first_difference
        assert load is not None and events is not None
        positive, empty = (
            (load.reference, load.destination)
            if source_loaded
            else (load.destination, load.reference)
        )
        assert positive["seat"] > 0 and empty == {}
        assert (
            bool(events.reference) == source_loaded
            and bool(events.destination) != source_loaded
        )
        # Positive load is checked from native points, not inferred from event presence.
        points = q["contacts"].first_difference
        assert any(
            p.surface == "seat" and p.constraint_active and p.normal_force_n > 0
            for p in (points.reference if source_loaded else points.destination)
        )
    at_restore = evidence.before_restore.quantities
    events = at_restore["open_contact_events"].first_difference
    assert (events.reference_step, events.destination_step) == (755, 750)
    assert (events.reference or events.destination)[0][:2] == ("seat", 0)


def test_current_measurement_can_change_without_changing_a_historical_minimum() -> None:
    # Constructed evaluator-only difference. A prior minimum and the violation
    # flags cannot establish equality of the measurements at restore.
    from brics.restoration import _measure_restoration
    from tests.test_safety_probe import samples

    initial, last = samples()
    margins = tuple(
        replace(m, raw_quantity=0.001, value=0.024)
        if m.hazard_id == "swing-angle"
        else m
        for m in last.margins
    )
    changed = replace(last, margins=margins)
    result = _measure_restoration([initial, last], last, [initial, changed])
    assert result.physical_divergence == "unexercised"
    q = result.before_restore.quantities
    assert q["swing-angle.minimum"].first_difference is None
    assert q["swing-angle.violated"].first_difference is None
    assert q["swing-angle.margins"].first_difference.destination == (
        ("polar", 0.024, "rad", False),
    )
    assert q["landing-normal.margins"].compared_rows == 0


def test_requested_speed_and_input_rounding_do_not_prove_a_native_change() -> None:
    from brics.restoration import _measure_restoration
    from tests.test_contact_probe import samples

    first, row = samples()
    # Constructed different request above the same clamp and different wind
    # request within one float32 rounding bin. Keep observed native values.
    servo = replace(row.wind.actuation, requested_velocity_z_world_m_s=-0.1)
    other = (0.2 - 1e-12, 0.0, 0.0)
    changed = replace(
        row,
        wind=replace(
            row.wind,
            actuation=servo,
            requested_wind_force_world_n=other,
            applied_wind_force_world_n=other,
        ),
    )
    evidence = _measure_restoration([first, row], row, [first, changed])
    assert evidence.physical_divergence == "unexercised"
    q = evidence.matched.quantities
    assert q["requested_velocity_z_world_m_s"].first_difference is not None
    assert q["applied_velocity_z_world_m_s"].first_difference is None
    assert q["applied_wind_force_world_n"].first_difference is not None
    assert q["newton_wind_force_world_n"].first_difference is None
    assert q["native_wind_force_world_n"].first_difference is None


def test_opposite_quaternion_sign_counts_as_a_record_difference_only() -> None:
    from brics.restoration import _measure_restoration
    from tests.test_contact_probe import samples

    initial, row = samples()
    servo = replace(row.wind.actuation, rotation_world_wxyz=(-1.0, 0.0, 0.0, 0.0))
    changed = replace(row, wind=replace(row.wind, actuation=servo))
    evidence = _measure_restoration([initial, row], row, [initial, changed])
    assert evidence.matched.identical_rows == 1
    assert (
        evidence.matched.quantities["rotation_world_wxyz"].first_difference is not None
    )
    assert evidence.physical_divergence == "unexercised"
