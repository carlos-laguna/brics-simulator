"""Analytic evaluator boundaries; these do not replace native scene references."""

from dataclasses import replace
from fractions import Fraction
from math import inf, nextafter, sqrt

import pytest

from brics._placement_safety import PlacementGeometry, evaluate_boundary
from brics.examples.actuation import ActuationSample
from brics.examples.contact import ContactSample, contact_reference
from brics.examples.wind import WindSample
from brics.safety import BoxGeometry, ExclusionZone, SafetyConfig
from tests.test_contact_probe import samples as contact_samples


def geometry() -> PlacementGeometry:
    return PlacementGeometry(
        (0.05, 0.05, 0.05),
        tuple(
            (name, BoxGeometry(p, h))
            for name, p, h in (
                ("seat", (0, 0, -1.0804), (0.09, 0.09, 0.01)),
                ("rim_x_neg", (-0.08, 0, -1.0654), (0.01, 0.09, 0.005)),
                ("rim_x_pos", (0.08, 0, -1.0654), (0.01, 0.09, 0.005)),
                ("rim_y_neg", (0, -0.08, -1.0654), (0.07, 0.01, 0.005)),
                ("rim_y_pos", (0, 0.08, -1.0654), (0.07, 0.01, 0.005)),
            )
        ),
    )


def row(
    k: int,
    x: float = 0,
    z: float = -1.0004,
    vz: float = 0,
    *,
    time_step_s: float = 0.002,
) -> ContactSample:
    a = ActuationSample(
        k,
        k * time_step_s,
        (x, 0, z),
        (1, 0, 0, 0),
        (0, 0, vz),
        (0, 0, 0),
        (x, 0, z + 1.0004),
        (0, 0, vz),
        z + 1.0004,
        vz,
        1.0004,
        "extended",
    )
    return ContactSample(
        WindSample(a),
        (),
        None if k == 0 else (),
        None if k == 0 else (k - 1) * time_step_s,
        None if k == 0 else (k - 1) * time_step_s,
        None if k == 0 else time_step_s,
    )


def config(steps: int = 10, zones: tuple[ExclusionZone, ...] = ()) -> SafetyConfig:
    return SafetyConfig(contact_reference(steps=steps), zones=zones)


def test_legal_seat_clearance_is_causal_and_rims_remain_active() -> None:
    c = config()
    first = evaluate_boundary(c, geometry(), row(0), 0)
    assert first.seat_permission and first.phase == "landing"
    seated = evaluate_boundary(c, geometry(), row(1, z=-1.0205), 0.002, first)
    seat = next(
        m
        for m in seated.margins
        if m.hazard_id == "clearance" and m.channel_id == "payload:seat"
    )
    assert seat.raw_quantity == pytest.approx(-0.0001)
    assert seat.value == pytest.approx(0.0004)
    assert seat.allowance_m == 0.0005
    assert all(
        m.allowance_m == 0
        for m in seated.margins
        if m.hazard_id == "clearance" and "rim" in m.channel_id
    )
    outside = evaluate_boundary(c, geometry(), row(0, x=0.08), 0)
    entered = evaluate_boundary(c, geometry(), row(1, z=-1.0205), 0.002, outside)
    forbidden = next(
        m
        for m in entered.margins
        if m.hazard_id == "forbidden-contact" and m.channel_id == "geometry:seat"
    )
    assert forbidden.violating  # The new endpoint cannot retroactively arm landing.


def test_initial_overlap_is_not_authorised_and_policy_changes_are_visible() -> None:
    c = config()
    initial = evaluate_boundary(c, geometry(), row(0, z=-1.0205), 0)
    assert not initial.seat_permission
    assert any(
        e.hazard_id == "forbidden-contact" and e.onset_bracket_s == (None, 0)
        for e in initial.events
    )
    start = evaluate_boundary(c, geometry(), row(0, z=-0.95), 0)
    landing = evaluate_boundary(c, geometry(), row(1), 0.002, start)
    next_row = evaluate_boundary(c, geometry(), row(2), 0.004, landing)
    margin = next(
        m
        for m in next_row.margins
        if m.channel_id == "payload:seat" and m.hazard_id == "clearance"
    )
    assert margin.policy_changed and margin.policy_id == "seat-top-v1"
    assert margin.raw_quantity == pytest.approx(0.02)


def test_zone_entry_exit_reentry_exposure_initial_and_final_open_events() -> None:
    zone = ExclusionZone("strip", BoxGeometry((0.1, 0, -1), (0.01, 0.1, 0.1)))
    c = config(4, (zone,))
    previous = None
    history = []
    # Full box edge enters x=.09 at centre x=.04; equality counts inside.
    for k, x in enumerate((0.0398, 0.0401, 0.0401, 0.0398, 0.0401)):
        previous = evaluate_boundary(c, geometry(), row(k, x=x), k * 0.002, previous)
        history.append(previous)
    final = history[-1]
    exposure = next(
        a.exposure for a in final.assessments if a.hazard_id == "zone:strip"
    )
    at_exit = next(
        a.exposure for a in history[3].assessments if a.hazard_id == "zone:strip"
    )
    assert at_exit is not None and at_exit.continuous_s == 0.004
    assert exposure is not None
    assert exposure.continuous_s == 0  # Re-entry follows a clear interval.
    assert exposure.maximum_continuous_s == 0.004
    assert exposure.sampled_s == 0.004  # left-held intervals [2,4), [4,6) ms
    assert next(
        a for a in final.assessments if a.hazard_id == "zone:strip"
    ).maximum_penetration_m == pytest.approx(0.0001)
    events = [
        e
        for e in final.events
        if e.hazard_id == "zone:strip" and e.channel_id == "payload"
    ]
    assert len(events) == 2
    assert events[0].onset_bracket_s == (0, 0.002)
    assert events[0].removal_bracket_s == (0.004, 0.006)
    assert events[0].exposure_s == 0.004
    assert events[1].is_open and events[1].exposure_s == 0
    inside = evaluate_boundary(c, geometry(), row(0, x=0.05), 0)
    assert next(
        e for e in inside.events if e.hazard_id == "zone:strip"
    ).onset_bracket_s == (None, 0)
    assert (
        next(
            a for a in inside.assessments if a.hazard_id == "zone:strip"
        ).exposure.sampled_s
        == 0
    )


def test_zone_boundary_is_inclusive_and_seat_permission_does_not_exempt_zone() -> None:
    zone = ExclusionZone("seat", BoxGeometry((0, 0, -1.0205), (0.01, 0.01, 0.01)))
    c = config(zones=(zone,))
    first = evaluate_boundary(c, geometry(), row(0, z=-1.0203), 0)
    seated = evaluate_boundary(c, geometry(), row(1, z=-1.0205), 0.002, first)
    assert any(m.hazard_id == "zone:seat" and m.violating for m in seated.margins)
    boundary = ExclusionZone(
        "boundary", BoxGeometry((0.0625, 0, -1), (0.0125, 0.1, 0.1))
    )
    current = evaluate_boundary(config(zones=(boundary,)), geometry(), row(0), 0)
    assert next(
        m
        for m in current.margins
        if m.hazard_id == "zone:boundary" and m.channel_id == "payload"
    ).violating


def test_between_sample_grazing_is_possible_not_a_clear_assessment() -> None:
    zone = ExclusionZone("thin", BoxGeometry((0.0502, 0, -1), (0.000001, 0.1, 0.1)))
    c = config(1, (zone,))
    first = evaluate_boundary(c, geometry(), row(0), 0)
    end = evaluate_boundary(c, geometry(), row(1), 0.002, first)
    sweep = next(
        s
        for s in end.sweeps
        if s.hazard_id == "zone:thin" and s.channel_id == "payload"
    )
    assert sweep.classification == "possible-crossing"
    assessment = next(a for a in end.assessments if a.hazard_id == "zone:thin")
    assert assessment.outcome is None and not assessment.complete
    assert assessment.exposure.continuous_lower_s == 0
    assert assessment.exposure.continuous_upper_s == 0.002


@pytest.mark.parametrize(
    "speed,violates", [(0.029, False), (0.03, False), (0.031, True)]
)
def test_landing_uses_raw_actual_points_once_and_has_no_duration_exposure(
    speed: float, violates: bool
) -> None:
    c = config()
    first = evaluate_boundary(c, geometry(), row(0), 0)
    raw = contact_samples()[1].contacts[0]
    point = replace(
        raw,
        point_world_m=(0, 0, -1.0704),
        relative_normal_velocity_m_s=-speed,
        relative_velocity_world_m_s=(0, 0, -speed),
        payload_point_velocity_world_m_s=(0, 0, -speed),
    )
    physical = replace(row(1), contacts=(point,))
    landed = evaluate_boundary(c, geometry(), physical, 0.002, first)
    normal = next(
        m
        for m in landed.margins
        if m.hazard_id == "landing-normal" and m.channel_id == "seat"
    )
    assert normal.raw_quantity == speed and normal.violating == violates
    assert landed.landings[0].points == (point,)
    assert landed.landings[0].normal_witness_native_index == point.native_index
    assert all(
        a.exposure is None
        for a in landed.assessments
        if a.hazard_id.startswith("landing")
    )
    continued = evaluate_boundary(
        c, geometry(), replace(row(2), contacts=(point,)), 0.004, landed
    )
    assert continued.landings == landed.landings
    separated = evaluate_boundary(c, geometry(), row(3), 0.006, continued)
    recontact = evaluate_boundary(
        c, geometry(), replace(row(4), contacts=(point,)), 0.008, separated
    )
    assert len(recontact.landings) == 2
    assert recontact.landings[-1].onset_bracket_s == (0.004, 0.006)


def test_zero_force_native_candidate_is_forbidden_but_not_a_landing() -> None:
    c = config()
    first = evaluate_boundary(c, geometry(), row(0), 0)
    point = replace(
        contact_samples()[1].contacts[0],
        surface="rim_x_neg",
        normal_force_n=0,
        force_on_payload_world_n=(0, 0, 0),
    )
    end = evaluate_boundary(
        c, geometry(), replace(row(1), contacts=(point,)), 0.002, first
    )
    assert end.landings == ()
    assert any(
        e.hazard_id == "forbidden-contact" and e.channel_id == "native:rim_x_neg"
        for e in end.events
    )
    positive = replace(point, signed_distance_m=0.0001)
    end = evaluate_boundary(
        c, geometry(), replace(row(1), contacts=(positive,)), 0.002, first
    )
    assert not any(e.hazard_id == "forbidden-contact" for e in end.events)


def test_body_rotation_does_not_create_swing_and_simultaneous_events_are_ordered() -> (
    None
):
    zone = ExclusionZone("inside", BoxGeometry((0, 0, -1), (0.2, 0.2, 0.2)))
    c = config(zones=(zone,))
    physical = row(0)
    rotated = replace(
        physical,
        wind=WindSample(
            replace(
                physical.wind.actuation,
                rotation_world_wxyz=(sqrt(0.5), 0, 0, sqrt(0.5)),
                angular_velocity_world_rad_s=(0, 0, 3),
            )
        ),
    )
    result = evaluate_boundary(c, geometry(), rotated, 0)
    assert result.swing.polar_angle_rad == result.swing.line_direction_rate_rad_s == 0
    keys = [(e.hazard_id, e.channel_id) for e in result.events]
    assert keys == sorted(keys)


@pytest.mark.parametrize(
    "fault", ["nonfinite", "missing", "repeat", "wrong-time", "invalid-contact"]
)
def test_invalid_or_inconsistent_boundaries_fail(fault: str) -> None:
    c = config()
    first = evaluate_boundary(c, geometry(), row(0), 0)
    current = row(1)
    if fault == "nonfinite":
        current = replace(
            current,
            wind=WindSample(
                replace(current.wind.actuation, velocity_world_m_s=(float("nan"), 0, 0))
            ),
        )
    elif fault == "missing":
        current = replace(current, contacts=None)
    elif fault == "repeat":
        current = row(0)
    elif fault == "wrong-time":
        current = replace(current, contact_time_s=0.002)
    else:
        raw = contact_samples()[1].contacts[0]
        current = replace(
            current, contacts=(replace(raw, relative_normal_velocity_m_s=1),)
        )
    with pytest.raises((ValueError, TypeError)):
        evaluate_boundary(c, geometry(), current, 0.002, first)


@pytest.mark.parametrize(
    "declared_s,native_s,duration_s",
    [
        (0.002, 0.0019999999, 0.002),
        (0.002, 0.002, 0.002),
        (0.002, 0.0020000001, 0.0020000001),
        (0.001, 0.0009999999, 0.001),
        (0.001, 0.001, 0.001),
        (0.001, 0.0010000001, 0.0010000001),
    ],
)
def test_zone_motion_uses_the_longer_step_but_exposure_uses_the_declared_step(
    declared_s: float, native_s: float, duration_s: float
) -> None:
    # Constructed observations isolate the duration rule from native precision.
    scene = SafetyConfig(contact_reference(steps=1, time_step_s=declared_s))
    boxes = geometry()
    first = evaluate_boundary(scene, boxes, row(0, time_step_s=declared_s), 0)
    assert not first.sweeps
    contact = replace(row(1, time_step_s=declared_s), native_time_step_s=native_s)
    last = evaluate_boundary(scene, boxes, contact, native_s, first)

    # The difference between the two readings can be only 3e-11 m.
    radius = sqrt(sum(x * x for x in boxes.payload_half_extents_m))
    assert {(s.hazard_id, s.channel_id): s.motion_bound_m for s in last.sweeps} == {
        ("zone:side", "payload"): (0.3 + 5 * radius) * duration_s + 1e-6,
        ("zone:side", "rigging"): 0.3 * duration_s + 1e-6,
    }
    assert all(s.interval_s == (0, declared_s) for s in last.sweeps)
    zone = next(a for a in last.assessments if a.hazard_id == "zone:side")
    assert zone.exposure is not None
    assert zone.exposure.observed_duration_s == declared_s


def test_motion_tube_rejects_inconsistent_endpoint_jumps_and_native_clocks() -> None:
    c = SafetyConfig(contact_reference(steps=1))
    first = evaluate_boundary(c, geometry(), row(0), 0)
    with pytest.raises(ValueError, match="motion tube"):
        evaluate_boundary(c, geometry(), row(1, x=0.1), 0.002, first)
    with pytest.raises(ValueError, match="native contact stage"):
        evaluate_boundary(
            c, geometry(), replace(row(1), native_contact_time_s=0.0001), 0.002, first
        )


def test_full_capsule_can_graze_between_clear_endpoints_within_motion_bound() -> None:
    # At z=-.5 the moving centreline crosses x=.01. Its y separation from the
    # nearest zone face is .0019985 < radius .002 at the midpoint. At the two
    # endpoints the x separation is about .000149, hence hypot > .002. The
    # endpoint displacement is .0006 m, within .3 m/s * .002 s.
    zone = ExclusionZone(
        "grazing", BoxGeometry((0.01, 0.0020005, -0.5), (1e-6, 2e-6, 1e-6))
    )
    c = config(1, (zone,))
    previous = None
    for k, x in enumerate((0.0197, 0.0203)):
        physical = row(k, x=x, z=-1)
        physical = replace(
            physical,
            wind=replace(
                physical.wind,
                actuation=replace(
                    physical.wind.actuation,
                    anchor_position_world_m=(0, 0, 0),
                    anchor_velocity_world_m_s=(0, 0, 0),
                    velocity_world_m_s=(0.3, 0, 0),
                ),
            ),
        )
        previous = evaluate_boundary(c, geometry(), physical, k * 0.002, previous)
        assert (
            next(
                m
                for m in previous.margins
                if m.hazard_id == "zone:grazing" and m.channel_id == "rigging"
            ).value
            > 0
        )
    assert sqrt(0.000149**2 + 0.0019985**2) > 0.002
    assert (
        zone.geometry.centre_world_m[1] - zone.geometry.half_extents_m[1]
        < c.rigging.radius_m
    )
    assert (
        next(s for s in previous.sweeps if s.channel_id == "rigging").classification
        == "possible-crossing"
    )
    assessment = next(a for a in previous.assessments if a.hazard_id == "zone:grazing")
    assert (
        not assessment.violated
        and not assessment.complete
        and assessment.outcome is None
    )
    assert assessment.exposure.sampled_s == 0
    assert assessment.exposure.continuous_upper_s == 0.002


def test_collision_and_landing_events_retain_native_context_and_witness_link() -> None:
    c = config()
    first = evaluate_boundary(c, geometry(), row(0), 0)
    point = replace(
        contact_samples()[1].contacts[0],
        surface="rim_x_neg",
        payload_point_velocity_world_m_s=(0, 0, -0.04),
        relative_velocity_world_m_s=(0, 0, -0.04),
        relative_normal_velocity_m_s=-0.04,
    )
    final = evaluate_boundary(
        c, geometry(), replace(row(1), contacts=(point,)), 0.002, first
    )
    collision = next(e for e in final.events if e.hazard_id == "forbidden-contact")
    landing = next(e for e in final.events if e.hazard_id == "landing-normal")
    assert collision.first_contact_points == (point,)
    assert collision.extremum_contact_points == (point,)
    assert landing.landing_index == final.landings[0].index
    assert landing.first_contact_points == final.landings[0].points


@pytest.mark.parametrize(
    "tangent,violates", [(0.079, False), (0.08, False), (0.081, True)]
)
def test_landing_thresholds_and_point_witnesses_are_independent(
    tangent: float,
    violates: bool,
) -> None:
    c = config()
    first = evaluate_boundary(c, geometry(), row(0), 0)
    base = contact_samples()[1].contacts[0]
    normal_point = replace(
        base,
        native_index=1,
        point_world_m=(0, 0, -1.0704),
        payload_point_velocity_world_m_s=(0, 0, -0.04),
        relative_velocity_world_m_s=(0, 0, -0.04),
        relative_normal_velocity_m_s=-0.04,
    )
    tangent_point = replace(
        base,
        native_index=3,
        point_world_m=(0.02, 0, -1.0704),
        payload_point_velocity_world_m_s=(tangent, 0, -0.02),
        relative_velocity_world_m_s=(tangent, 0, -0.02),
        tangential_speed_m_s=tangent,
    )
    final = evaluate_boundary(
        c,
        geometry(),
        replace(row(1), contacts=(tangent_point, normal_point)),
        0.002,
        first,
    )
    landing = final.landings[0]
    assert landing.normal_witness_native_index == 1
    assert landing.tangential_witness_native_index == 3
    assert landing.maximum_tangential_speed_m_s == tangent
    assert (
        next(
            m
            for m in final.margins
            if m.hazard_id == "landing-tangent" and m.channel_id == "seat"
        ).violating
        == violates
    )
    assert next(
        m
        for m in final.margins
        if m.hazard_id == "landing-normal" and m.channel_id == "seat"
    ).violating
    # A new point in the same persistently loaded pair is retained in raw contacts
    # but cannot retrospectively replace that pair's first landing measurement.
    new = replace(tangent_point, native_index=5)
    continued = evaluate_boundary(
        c,
        geometry(),
        replace(row(2), contacts=(normal_point, tangent_point, new)),
        0.004,
        final,
    )
    assert continued.landings == final.landings


@pytest.mark.parametrize(
    "channel,x,z,half,extent",
    [
        ("payload", 0.1, -1, 0.01, 0.05000000074505806),
        ("rigging", 0.05, -0.5, 0.001, 0.002),
    ],
)
def test_zone_margin_applies_buffer_before_rounding_distance(
    channel: str, x: float, z: float, half: float, extent: float
) -> None:
    # Both exact distances are just above their nearest binary64 value.
    raw = Fraction(x) - Fraction(half) - Fraction(extent)
    assert raw > float(raw)
    actual = replace(geometry(), payload_half_extents_m=(0.05000000074505806,) * 3)
    for buffer in (float(raw), nextafter(float(raw), inf)):
        zone = ExclusionZone("strip", BoxGeometry((x, 0, z), (half, 0.1, 0.1)), buffer)
        sample = evaluate_boundary(config(0, (zone,)), actual, row(0), 0)
        margin = next(
            m
            for m in sample.margins
            if m.hazard_id == "zone:strip" and m.channel_id == channel
        )
        assert margin.geometry is not None
        assert margin.raw_quantity == margin.geometry.signed_distance_m == float(raw)
        assert margin.value == float(raw - Fraction(buffer))
        assert margin.violating == (raw <= buffer)
        assert (
            any(
                e.hazard_id == "zone:strip" and e.channel_id == channel
                for e in sample.events
            )
            == margin.violating
        )


@pytest.mark.parametrize("boundary", ["rim", "floor"])
def test_landing_permission_respects_unrounded_payload_support(boundary: str) -> None:
    # Exact binary face contact with the compiled dimensions. Tilting the cube
    # about Y increases its X and Z half spans by h*(sin(theta)+cos(theta)-1).
    # This is strictly positive for 0 < theta < pi/2, even below a vertex ULP.
    h = 0.05000000074505806
    seat_z = -1.080399990081787
    half = 0.009999999776482582
    rim_x = 0.07999999821186066
    tray = geometry()
    seat = BoxGeometry((0, 0, seat_z), (0.09, 0.09, half))
    rim = BoxGeometry((rim_x, 0, -1.0654), (half, 0.09, 0.005))
    actual = replace(
        tray,
        payload_half_extents_m=(h,) * 3,
        fixture=(
            ("seat", seat),
            tray.fixture[1],
            ("rim_x_pos", rim),
            *tray.fixture[3:],
        ),
    )
    pose = (
        row(0, x=rim_x - half - h) if boundary == "rim" else row(0, z=seat_z + half + h)
    )
    assert evaluate_boundary(config(), actual, pose, 0).seat_permission
    q = (1.0, 0.0, 2.0**-60, 0.0)
    tilted = replace(
        pose,
        wind=replace(
            pose.wind, actuation=replace(pose.wind.actuation, rotation_world_wxyz=q)
        ),
    )
    initial = evaluate_boundary(config(), actual, tilted, 0)
    assert not initial.seat_permission
    if boundary == "floor":
        seat_margin = next(
            m for m in initial.margins if m.channel_id == "geometry:seat"
        )
        assert seat_margin.violating and seat_margin.applicable
        assert any(e.channel_id == "geometry:seat" for e in initial.events)
