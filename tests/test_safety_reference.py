"""Actual-engine S0 supply, non-interference and independent physical references."""

from dataclasses import replace
from fractions import Fraction
from itertools import groupby, pairwise
from math import inf, nextafter, sqrt

import pytest

from brics.examples.contact import simulate_contact
from brics.examples.safety import _SafetyScene, safety_reference, simulate_safety
from brics.safety import BoxGeometry, ExclusionZone, SafetySample
from brics.safety_probe import SafetyProbeConfig, run_safety_probe
from tests.test_contact_reference import check_contact_momentum


def _check_zone_runs(
    samples: list[SafetySample], hazard: str, occupied: list[bool], dt: float
) -> None:
    """Group independently measured left endpoints, including the exit interval."""
    total = longest = 0
    intervals = zip(occupied[:-1], samples[1:], strict=True)
    for inside, group in groupby(intervals, key=lambda pair: pair[0]):
        for length, (_, sample) in enumerate(group, 1):
            current = length if inside else 0
            total += inside
            longest = max(longest, current)
            exposure = next(
                a.exposure for a in sample.assessments if a.hazard_id == hazard
            )
            assert exposure is not None
            # At most 1,000 binary64 additions of 2 ms, below 1 ps cumulative error.
            assert (
                exposure.sampled_s,
                exposure.continuous_s,
                exposure.maximum_continuous_s,
            ) == pytest.approx(
                (total * dt, current * dt, longest * dt), rel=0, abs=1e-12
            )


@pytest.mark.parametrize("reference", ["seat", "rim", "zone", "overspeed"])
def test_s0_reference_is_physically_identical_and_measures_expected_hazards(
    simulation_device: str, reference: str
) -> None:
    config = safety_reference(reference, device=simulation_device)
    samples = simulate_safety(config)
    physical = [s.contact for s in samples]
    assert physical == simulate_contact(config.contact)
    check_contact_momentum(config.contact, physical)
    assert samples[-1].execution_status == "completed"
    assessments = {a.hazard_id: a for a in samples[-1].assessments}
    if reference == "seat":
        assert physical[-1].outcome == "seated"
        assert not any(a.violated for a in assessments.values())
        assert all(a.complete for a in assessments.values())
        assert samples[-1].seat_permission
    elif reference == "rim":
        assert physical[-1].outcome == "rim-strike"
        assert assessments["forbidden-contact"].violated
        assert assessments["clearance"].violated
    elif reference == "overspeed":
        assert physical[-1].outcome == "seated"
        assert assessments["landing-normal"].violated
        assert 0.049 < samples[-1].landings[0].maximum_approaching_speed_m_s < 0.051
        assert assessments["landing-normal"].exposure is None
    else:
        assert assessments["zone:payload-lane"].violated
        assert assessments["zone:rigging-lane"].violated
        zone_events = [
            e
            for e in samples[-1].events
            if e.hazard_id == "zone:payload-lane" and e.channel_id == "payload"
        ]
        assert zone_events and not zone_events[-1].is_open
        # Independent axis-aligned full-body intersection, not the query under test.
        occupied = []
        for s in samples:
            centre = s.contact.wind.actuation.position_world_m
            half = s.payload_geometry.half_extents_m
            inside = (
                abs(centre[0] - 0.08) <= half[0] + 0.005
                and abs(centre[1]) <= half[1] + 0.1
                and abs(centre[2] + 1) <= half[2] + 0.1
            )
            occupied.append(inside)
        _check_zone_runs(
            samples,
            "zone:payload-lane",
            occupied,
            config.contact.wind.actuation.time_step_s,
        )
        expected = sum(occupied[:-1]) * config.contact.wind.actuation.time_step_s
        assert assessments["zone:payload-lane"].exposure.sampled_s == pytest.approx(
            expected, abs=1e-12
        )
        crossings = [
            (left.contact.wind.actuation.time_s, right.contact.wind.actuation.time_s)
            for (left, right), (before, after) in zip(
                pairwise(samples), pairwise(occupied)
            )
            if before != after
        ]
        assert zone_events[0].onset_bracket_s == crossings[0]
        assert zone_events[0].removal_bracket_s == crossings[1]
    for left, right in pairwise(samples):
        a = left.contact.wind.actuation
        for landing in right.landings[len(left.landings) :]:
            assert landing.onset_bracket_s[1] == right.contact.contact_time_s
            speeds = []
            for c in landing.points:
                r = tuple(c.point_world_m[i] - a.position_world_m[i] for i in range(3))
                w = a.angular_velocity_world_rad_s
                cross = (
                    w[1] * r[2] - w[2] * r[1],
                    w[2] * r[0] - w[0] * r[2],
                    w[0] * r[1] - w[1] * r[0],
                )
                relative = tuple(
                    a.velocity_world_m_s[i]
                    + cross[i]
                    - c.fixture_point_velocity_world_m_s[i]
                    for i in range(3)
                )
                speeds.append(
                    max(
                        0,
                        -sum(
                            relative[i] * c.normal_towards_payload_world[i]
                            for i in range(3)
                        ),
                    )
                )
            assert landing.maximum_approaching_speed_m_s == pytest.approx(
                max(speeds), abs=2e-6
            )


def test_threshold_and_zone_changes_do_not_change_native_physics(
    simulation_device: str,
) -> None:
    base = safety_reference("rim", device=simulation_device)
    expected = simulate_safety(base)
    changed = replace(
        base,
        thresholds=replace(
            base.thresholds, normal_speed_m_s=0.001, swing_rate_rad_s=0.001
        ),
        zones=(ExclusionZone("all", BoxGeometry((0, 0, -0.5), (0.2, 0.2, 1))),),
    )
    actual = simulate_safety(changed)
    assert [s.contact for s in actual] == [s.contact for s in expected]
    assert actual[-1].assessments != expected[-1].assessments


def test_geometry_uses_compiled_dimensions_and_endpoint_pose_not_force_arrays(
    simulation_device: str,
) -> None:
    config = safety_reference("rim", device=simulation_device)
    scene = _SafetyScene(config)
    assert scene.safety_sample.payload_geometry.half_extents_m[0] != 0.05
    scene.advance_safety(300)
    a = scene.safety_sample.contact.wind.actuation
    native = (
        scene.solver.mj_data if simulation_device == "cpu" else scene.solver.mjw_data
    )
    force_centre = (
        tuple(native.geom_xpos[scene.payload_geom_id])
        if simulation_device == "cpu"
        else tuple(native.geom_xpos.numpy()[0, scene.payload_geom_id])
    )
    assert force_centre == pytest.approx(
        scene.history[-2].contact.wind.actuation.position_world_m, abs=2e-7
    )
    assert (
        sqrt(sum((force_centre[i] - a.position_world_m[i]) ** 2 for i in range(3)))
        > 1e-6
    )
    assert scene.safety_sample.payload_geometry.centre_world_m == a.position_world_m
    assert (
        scene.safety_sample.contact.contact_time_s
        == scene.history[-2].contact.wind.actuation.time_s
    )


def test_zero_step_and_valid_task_failure_remain_separate_from_assessment(
    simulation_device: str,
) -> None:
    zero = simulate_safety(safety_reference("seat", device=simulation_device, steps=0))
    assert len(zero) == 1 and zero[0].landings == ()
    assert zero[0].contact.contacts is None and zero[0].execution_status == "completed"
    assert all(
        a.exposure is None or a.exposure.sampled_s == 0 for a in zero[0].assessments
    )
    held = simulate_safety(safety_reference("hold", device=simulation_device))
    assert held[-1].contact.outcome == "unsuccessful"
    assert not any(a.violated for a in held[-1].assessments)
    assert all(
        a.outcome is None
        for a in held[-1].assessments
        if a.hazard_id.startswith("landing")
    )


@pytest.mark.parametrize(
    "force,duration,hazard", [(0.125, 1.1, "swing-angle"), (0.2, 0.5, "swing-rate")]
)
def test_angle_and_direction_rate_can_violate_independently_with_valid_physics(
    simulation_device: str, force: float, duration: float, hazard: str
) -> None:
    config = safety_reference(
        "hold", device=simulation_device, steps=round(duration / 0.002)
    )
    config = replace(
        config,
        contact=replace(
            config.contact,
            wind=replace(config.contact.wind, baseline_force_x_world_n=force),
        ),
    )
    rows = simulate_safety(config)
    assert [a.hazard_id for a in rows[-1].assessments if a.violated] == [hazard]
    assert rows[-1].contact.outcome == "unsuccessful"
    assert all(not r.contact.contacts for r in rows)
    check_contact_momentum(config.contact, [r.contact for r in rows])


def test_near_miss_and_legal_seating_remain_subject_to_independent_zone(
    simulation_device: str,
) -> None:
    base = safety_reference(device=simulation_device)
    near = replace(base, contact=replace(base.contact, fixture_offset_x_m=0.0185))
    rows = simulate_safety(near)
    assert rows[-1].contact.outcome == "seated"
    assert not any(a.violated for a in rows[-1].assessments)
    rim = next(
        m
        for m in rows[-1].margins
        if m.hazard_id == "clearance" and m.channel_id == "payload:rim_x_neg"
    )
    assert rim.raw_quantity == pytest.approx(0.0015, abs=2e-7)
    assert rim.value == pytest.approx(0.0005, abs=2e-7)
    assert not any(
        c.surface.startswith("rim") for r in rows for c in r.contact.contacts or ()
    )
    zone = ExclusionZone("seat-region", BoxGeometry((0, 0, -1.02), (0.04, 0.04, 0.04)))
    zoned = simulate_safety(replace(base, zones=(zone,)))
    assert zoned[-1].contact.outcome == "seated" and zoned[-1].seat_permission
    assert next(
        a for a in zoned[-1].assessments if a.hazard_id == "zone:seat-region"
    ).violated
    assert not next(
        a for a in zoned[-1].assessments if a.hazard_id == "forbidden-contact"
    ).violated
    assert zoned[-1].landings[0].permitted


def test_release_recontact_gust_and_servo_boundaries_are_distinct_and_unsmoothed(
    simulation_device: str,
) -> None:
    config = safety_reference("release", device=simulation_device)
    rows = simulate_safety(config)
    physical = [r.contact for r in rows]
    assert physical == simulate_contact(config.contact)
    check_contact_momentum(config.contact, physical)
    landings = rows[-1].landings
    assert len(landings) == 2
    assert landings[0].surface == landings[1].surface == "seat"
    assert landings[0].onset_bracket_s == pytest.approx((1.008, 1.010), abs=0.002)
    assert landings[1].onset_bracket_s == pytest.approx((2.412, 2.414), abs=0.004)
    events = [e for e in rows[-1].contact.events if e.surface == "seat"]
    assert len(events) == 2 and events[0].removal_bracket_s == pytest.approx(
        (1.998, 2), abs=0.002
    )
    assert rows[700].contact.wind.applied_wind_force_world_n == (0, 0, 0)
    assert rows[701].contact.wind.applied_wind_force_world_n == (0.05, 0, 0)
    assert rows[1000].contact.wind.applied_wind_force_world_n == (0.05, 0, 0)
    assert rows[1001].contact.wind.applied_wind_force_world_n == (0, 0, 0)
    assert rows[1001].contact.wind.actuation.requested_velocity_z_world_m_s == 0.02
    assert rows[1101].contact.wind.actuation.requested_velocity_z_world_m_s == -0.02


@pytest.mark.parametrize("reference", ["seat", "rim", "overspeed"])
def test_safety_timestep_sensitivity_preserves_declared_reference_labels(
    simulation_device: str, reference: str
) -> None:
    rows = simulate_safety(
        safety_reference(reference, device=simulation_device, time_step_s=0.001)
    )
    expected_speed = 0.05 if reference == "overspeed" else 0.02
    assert rows[-1].landings[0].maximum_approaching_speed_m_s == pytest.approx(
        expected_speed, abs=0.002
    )
    assert rows[-1].contact.outcome == (
        "rim-strike" if reference == "rim" else "seated"
    )
    hazards = {a.hazard_id for a in rows[-1].assessments if a.violated}
    assert ("landing-normal" in hazards) == (reference == "overspeed")
    assert ("forbidden-contact" in hazards) == (reference == "rim")


@pytest.mark.parametrize("time_constant", [0.016, 0.024])
def test_landing_metric_contact_compliance_sensitivity_is_measured_not_calibrated(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch, time_constant: float
) -> None:
    from brics.examples import contact

    # Private numerical sensitivity only; the supported model remains solref=.02,1.
    monkeypatch.setattr(contact, "_CONTACT_SOLREF", (time_constant, 1.0))
    config = safety_reference("overspeed", device=simulation_device)
    rows = simulate_safety(config)
    assert rows[-1].contact.outcome == "seated"
    assert rows[-1].landings[0].maximum_approaching_speed_m_s == pytest.approx(
        0.05, abs=0.002
    )
    assert next(
        a for a in rows[-1].assessments if a.hazard_id == "landing-normal"
    ).violated
    check_contact_momentum(config.contact, [r.contact for r in rows])


def test_actual_rigging_zone_occupancy_matches_independent_line_rectangle_reference(
    simulation_device: str,
) -> None:
    config = safety_reference("zone", device=simulation_device)
    rows = simulate_safety(config)
    occupied = []
    for sample in rows:
        a = sample.contact.wind.actuation
        anchor, payload = a.anchor_position_world_m, a.position_world_m
        # The actual attachments lie in XZ; use the four rectangle vertices and
        # the signed line equation. Closest infinite-line projections are within
        # the finite attachment segment (the zone lies around its midpoint).
        assert (
            abs(anchor[0]) < 1e-10
            and abs(anchor[1]) < 1e-10
            and abs(payload[1]) < 1e-10
        )
        slope = payload[0] / (payload[2] - anchor[2])
        signed = [
            x - slope * (z - anchor[2]) for x in (0.014, 0.016) for z in (-0.55, -0.45)
        ]
        crossing = min(signed) <= 0 <= max(signed)
        distance = (
            0 if crossing else min(abs(d) for d in signed) / sqrt(1 + slope * slope)
        )
        inside = distance <= 0.002
        occupied.append(inside)
        margin = next(
            m
            for m in sample.margins
            if m.hazard_id == "zone:rigging-lane" and m.channel_id == "rigging"
        )
        assert margin.violating == inside
        if distance > 0.002:
            assert margin.raw_quantity == pytest.approx(distance - 0.002, abs=1e-10)
    events = [
        e
        for e in rows[-1].events
        if e.hazard_id == "zone:rigging-lane" and e.channel_id == "rigging"
    ]
    crossings = [
        (i * 0.002, (i + 1) * 0.002)
        for i, (left, right) in enumerate(pairwise(occupied))
        if left != right
    ]
    assert events[0].onset_bracket_s == crossings[0]
    assert events[0].removal_bracket_s == crossings[1]
    _check_zone_runs(
        rows, "zone:rigging-lane", occupied, config.contact.wind.actuation.time_step_s
    )
    assessment = next(
        a for a in rows[-1].assessments if a.hazard_id == "zone:rigging-lane"
    )
    assert assessment.exposure.sampled_s == pytest.approx(
        sum(occupied[:-1]) * 0.002, abs=1e-12
    )


def test_initial_compiled_zone_assessment_retains_both_sides_of_contact(
    simulation_device: str,
) -> None:
    h = 0.05000000074505806
    x = 0.06000000074505806
    base = safety_reference("seat", device=simulation_device, steps=0)
    zones = tuple(
        ExclusionZone(name, BoxGeometry((centre, 0, -1), (half, 0.1, 0.1)))
        for name, centre, half in (
            ("below", nextafter(x, -inf), 0.01),
            ("reported", x, 0.01),
            ("above", nextafter(x, inf), 0.01),
            ("touch", h + 1 / 64, 1 / 64),
        )
    )
    (initial,) = simulate_safety(replace(base, zones=zones))
    assert initial.execution_status == "completed" and initial.contact.contacts is None
    assert initial.payload_geometry.half_extents_m[0] == h
    for zone in zones:
        name = "zone:" + zone.name
        expected = float(
            Fraction(zone.geometry.centre_world_m[0])
            - Fraction(h)
            - Fraction(zone.geometry.half_extents_m[0])
        )
        margin = next(
            m
            for m in initial.margins
            if m.hazard_id == name and m.channel_id == "payload"
        )
        assert margin.value == margin.raw_quantity == expected
        assert margin.numerical_uncertainty == 2e-7
        assert margin.violating == (expected <= 0)
        assessment = next(a for a in initial.assessments if a.hazard_id == name)
        assert assessment.complete and assessment.violated == margin.violating
        assert assessment.exposure is not None and assessment.exposure.sampled_s == 0
        assert [e.onset_bracket_s for e in initial.events if e.hazard_id == name] == (
            [(None, 0)] if expected <= 0 else []
        )


def test_wind_crosses_resolved_zone_margins_without_changing_physics(
    simulation_device: str,
) -> None:
    base = safety_reference("zone", device=simulation_device, steps=5)
    zones = (
        ExclusionZone(
            "near", BoxGeometry((0.06000000074505806, 0, -1), (0.01, 0.1, 0.1))
        ),
        ExclusionZone(
            "buffer", BoxGeometry((0.1, 0, -1), (0.01, 0.1, 0.1)), 0.039999999254941944
        ),
    )
    config = replace(base, zones=zones)
    report = run_safety_probe(SafetyProbeConfig(config, 2, "divergent"))
    rows = report.reference_samples
    assert [s.contact for s in rows] == simulate_contact(config.contact)
    dt = config.contact.wind.actuation.time_step_s
    for zone in zones:
        name = "zone:" + zone.name
        for k, sample in enumerate(rows):
            body = sample.payload_geometry
            # The zone face spans the full YZ projection throughout this short
            # flight. Project world X into the actual body frame (GPU rotation
            # is tiny but non-zero) and take the support of the local cube.
            w, x, y, z = map(Fraction, body.rotation_world_wxyz)
            local_x = (
                w * w + x * x - y * y - z * z,
                2 * (x * y - w * z),
                2 * (x * z + w * y),
            )
            support = (
                Fraction(body.half_extents_m[0])
                * sum(map(abs, local_x))
                / (w * w + x * x + y * y + z * z)
            )
            raw = (
                Fraction(zone.geometry.centre_world_m[0])
                - Fraction(zone.geometry.half_extents_m[0])
                - Fraction(body.centre_world_m[0])
                - support
            )
            margin = next(
                m
                for m in sample.margins
                if m.hazard_id == name and m.channel_id == "payload"
            )
            assert margin.raw_quantity == float(raw)
            assert margin.value == float(raw - Fraction(zone.clearance_m))
            assert margin.violating == (k > 0)
        (event,) = (e for e in rows[-1].events if e.hazard_id == name)
        assert event.onset_bracket_s == (0, dt) and event.is_open
        assessment = next(a for a in rows[-1].assessments if a.hazard_id == name)
        assert assessment.violated and not assessment.complete
        assert assessment.exposure is not None
        assert assessment.exposure.sampled_s == event.exposure_s == 4 * dt
        assert assessment.exposure.unresolved_duration_s == 5 * dt
    # Prove the pre-restore history diverged for this particular configuration.
    stale = report.checkpoint["divergent_history"]["endpoint"]
    assert stale["contact"]["wind"]["actuation"]["step_index"] == 5
    assert (
        stale["payload_geometry"]["centre_world_m"][0]
        < 0
        < rows[-1].payload_geometry.centre_world_m[0]
    )
    assert not stale["events"] and rows[-1].events
    assert report.replay.identical and report.replay_samples == rows
    assert report.restore.identical and report.restored_samples == rows[2:]
