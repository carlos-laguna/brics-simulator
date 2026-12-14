"""Pure completed-boundary measurement for the single bounded placement family."""

from dataclasses import asdict, dataclass, replace
from math import isfinite

from brics._placement_geometry import (
    BoxGeometry,
    GeometryQuery,
    Vector,
    _dot,
    _norm,
    _sub,
    box_distance,
    capsule_distance,
)
from brics.examples.contact import ContactPoint, ContactSample, _check_finite
from brics.examples.pendulum import _validate_steps
from brics.safety import (
    HazardAssessment,
    LandingMeasurement,
    SafetyConfig,
    SafetyEvent,
    SafetyExposure,
    SafetyMargin,
    SafetySample,
    ZoneSweep,
    hazard_declarations,
    measure_swing,
)

_SURFACES = ("seat", "rim_x_neg", "rim_x_pos", "rim_y_neg", "rim_y_pos")
_QUERY_UNCERTAINTY_M = 2e-7


@dataclass(frozen=True, slots=True)
class PlacementGeometry:
    """Immutable actual compiled geometry; fixture boxes are static world poses.

    Payload local transform and both attachment/COM offsets must be identity/zero
    in the scene adapter. The evaluator never obtains native handles.
    """

    payload_half_extents_m: Vector
    fixture: tuple[tuple[str, BoxGeometry], ...]

    def __post_init__(self) -> None:
        BoxGeometry(half_extents_m=self.payload_half_extents_m)
        if tuple(n for n, _ in self.fixture) != _SURFACES or any(
            not isinstance(b, BoxGeometry) for _, b in self.fixture
        ):
            raise ValueError(
                "Placement geometry requires the five ordered fixture boxes"
            )


def _region(payload: BoxGeometry, geometry: PlacementGeometry) -> bool:
    seat, xn, xp, yn, yp = (b for _, b in geometry.fixture)
    vertices = payload.vertices_world_m
    return (
        min(p[0] for p in vertices) >= xn.centre_world_m[0] + xn.half_extents_m[0]
        and max(p[0] for p in vertices) <= xp.centre_world_m[0] - xp.half_extents_m[0]
        and min(p[1] for p in vertices) >= yn.centre_world_m[1] + yn.half_extents_m[1]
        and max(p[1] for p in vertices) <= yp.centre_world_m[1] - yp.half_extents_m[1]
        and payload.centre_world_m[2] > seat.centre_world_m[2] + seat.half_extents_m[2]
        and min(p[2] for p in vertices)
        > seat.centre_world_m[2] - seat.half_extents_m[2]
    )


def _top_point(point: ContactPoint, geometry: PlacementGeometry) -> bool:
    seat, xn, xp, yn, yp = (b for _, b in geometry.fixture)
    x, y, z = point.point_world_m
    top = seat.centre_world_m[2] + seat.half_extents_m[2]
    return (
        point.surface == "seat"
        and point.normal_towards_payload_world[2] >= 1 - 2e-6
        and xn.centre_world_m[0] + xn.half_extents_m[0]
        <= x
        <= xp.centre_world_m[0] - xp.half_extents_m[0]
        and yn.centre_world_m[1] + yn.half_extents_m[1]
        <= y
        <= yp.centre_world_m[1] - yp.half_extents_m[1]
        and abs(z - top) <= 0.002 + _QUERY_UNCERTAINTY_M
    )


def _phase(
    payload: BoxGeometry,
    geometry: PlacementGeometry,
    contact: ContactSample,
    previous: SafetySample | None,
) -> tuple[str, bool]:
    seat = geometry.fixture[0][1]
    bottom = min(p[2] for p in payload.vertices_world_m)
    gap = bottom - seat.centre_world_m[2] - seat.half_extents_m[2]
    region = _region(payload, geometry)
    permission = region and (
        (0 <= gap <= 0.04 and contact.wind.actuation.velocity_world_m_s[2] <= 0)
        or (previous is not None and previous.seat_permission and gap <= 0.001)
    )
    loaded = any(
        c.surface == "seat" and c.normal_force_n > 0 for c in contact.contacts or ()
    )
    return (
        "dwell"
        if permission and loaded
        else "landing"
        if permission
        else "relift"
        if previous and previous.landings
        else "approach"
    ), permission


def _validate(
    config: SafetyConfig,
    contact: ContactSample,
    native_time_s: float,
    previous: SafetySample | None,
) -> None:
    if not isinstance(config, SafetyConfig) or not isinstance(contact, ContactSample):
        raise TypeError("Expected SafetyConfig and ContactSample")
    _check_finite(asdict(contact))
    a = contact.wind.actuation
    dt = config.contact.wind.actuation.time_step_s
    _validate_steps(a.step_index, config.contact.wind.actuation.steps)
    if not isfinite(native_time_s) or native_time_s < 0:
        raise ValueError("Invalid native clock")
    if a.time_s != a.step_index * dt or a.step_index != (
        0 if previous is None else previous.contact.wind.actuation.step_index + 1
    ):
        raise ValueError(
            "Safety boundaries must be consecutive, absolute and processed exactly once"
        )
    if not a.step_index:
        if (
            contact.contacts is not None
            or contact.contact_time_s is not None
            or native_time_s != 0
        ):
            raise ValueError("Initial native observations must be unavailable")
    elif (
        contact.contacts is None
        or contact.contact_time_s != (a.step_index - 1) * dt
        or contact.native_contact_time_s is None
        or contact.native_time_step_s is None
        or contact.native_time_step_s <= 0
        or previous is None
        or contact.native_contact_time_s != previous.native_time_s
    ):
        raise ValueError("Missing or inconsistent native contact stage")
    if previous is not None and native_time_s <= previous.native_time_s:
        raise ValueError("Native clock must advance")
    points = contact.contacts or ()
    if len({c.native_index for c in points}) != len(points):
        raise ValueError("Duplicate native contact index")
    for c in points:
        if (
            c.surface not in _SURFACES
            or c.normal_force_n < 0
            or (c.normal_force_n > 0 and not c.constraint_active)
        ):
            raise ValueError("Invalid contact surface/loading")
        n = c.normal_towards_payload_world
        v = _sub(c.payload_point_velocity_world_m_s, c.fixture_point_velocity_world_m_s)
        vn = _dot(v, n)
        tangent = _norm((v[0] - vn * n[0], v[1] - vn * n[1], v[2] - vn * n[2]))
        if (
            abs(_norm(n) - 1) > 2e-6
            or _norm(_sub(v, c.relative_velocity_world_m_s)) > 1e-10
            or abs(vn - c.relative_normal_velocity_m_s) > 1e-8
            or abs(tangent - c.tangential_speed_m_s) > 1e-8
        ):
            raise ValueError("Inconsistent native point velocity/frame")


def evaluate_boundary(
    config: SafetyConfig,
    geometry: PlacementGeometry,
    contact: ContactSample,
    native_time_s: float,
    previous: SafetySample | None = None,
) -> SafetySample:
    """Return new measurement/history from copied observations; no native operations.

    Args:
        config: Original physical and hazard declarations.
        geometry: Actual compiled dimensions and immutable fixture transforms.
        contact: Initial or next completed physical observation, including raw points.
        native_time_s: Actual accumulated endpoint clock, not reconstructed time.
        previous: Last processed boundary/history, or None only at initial state.

    Missing/non-finite/inconsistent inputs fail before a result is returned. Initial
    geometry is measured, initial native arrays are unavailable. The preceding
    boundary's phase evaluates both current native points and endpoint clearance;
    only then is the next causal phase selected.
    """
    _validate(config, contact, native_time_s, previous)
    a = contact.wind.actuation
    dt = config.contact.wind.actuation.time_step_s
    payload = BoxGeometry(
        a.position_world_m, geometry.payload_half_extents_m, a.rotation_world_wxyz
    )
    if previous and config.zones:
        native_dt = max(dt, contact.native_time_step_s or dt)
        # Verify the copied endpoints satisfy the declared tube before using it.
        # This is a consistency check, not a replacement for scene validity guards.
        translation_bound = 0.3 * native_dt + 1e-6
        corner_bound = (
            0.3 + 5 * _norm(geometry.payload_half_extents_m)
        ) * native_dt + 1e-6
        if (
            _norm(_sub(a.anchor_position_world_m, previous.rigging_start_world_m))
            > translation_bound
            or _norm(_sub(a.position_world_m, previous.rigging_end_world_m))
            > translation_bound
            or any(
                _norm(_sub(left, right)) > corner_bound
                for left, right in zip(
                    payload.vertices_world_m,
                    previous.payload_geometry.vertices_world_m,
                    strict=True,
                )
            )
        ):
            raise ValueError(
                "Endpoint displacement exceeds the declared zone motion tube"
            )
    phase, permission = _phase(payload, geometry, contact, previous)
    measured_phase = previous.phase if previous else phase
    permitted = previous.seat_permission if previous else permission
    region = _region(payload, geometry)
    old = {(m.hazard_id, m.channel_id): m for m in previous.margins} if previous else {}
    margins = []

    def add(
        hazard: str,
        channel: str,
        raw: float | None,
        threshold: float,
        units: str,
        *,
        distance: bool = False,
        closed: bool = False,
        allowance: float = 0,
        query: GeometryQuery | None = None,
        native: bool = False,
        available: bool = True,
        applicable: bool = True,
        reason: str = "",
        policy: str = "threshold-v1",
    ) -> SafetyMargin:
        value = (
            (raw - threshold + allowance if distance else threshold - raw)
            if raw is not None and available and applicable
            else None
        )
        prior = old.get((hazard, channel))
        margin = SafetyMargin(
            hazard,
            channel,
            value,
            units,
            raw,
            threshold,
            allowance,
            available,
            applicable,
            reason,
            None if value is None else value <= 0 if closed else value < 0,
            contact.contact_time_s if native else a.time_s,
            a.time_s,
            contact.native_contact_time_s if native else native_time_s,
            "native-force" if native else "endpoint",
            measured_phase,
            policy,
            prior is not None and prior.policy_id != policy,
            query,
            _QUERY_UNCERTAINTY_M if query else 0,
        )
        margins.append(margin)
        return margin

    threshold = config.thresholds
    swing = measure_swing(
        a.anchor_position_world_m,
        a.position_world_m,
        a.anchor_velocity_world_m_s,
        a.velocity_world_m_s,
    )
    add("swing-angle", "polar", swing.polar_angle_rad, threshold.swing_angle_rad, "rad")
    add(
        "swing-rate",
        "direction",
        swing.line_direction_rate_rad_s,
        threshold.swing_rate_rad_s,
        "rad/s",
    )
    for surface, fixture in geometry.fixture:
        for coverage in ("payload", "rigging"):
            query = (
                box_distance(payload, fixture)
                if coverage == "payload"
                else capsule_distance(
                    a.anchor_position_world_m,
                    a.position_world_m,
                    config.rigging.radius_m,
                    fixture,
                )
            )
            allowed = (
                coverage == "payload" and surface == "seat" and permitted and region
            )
            add(
                "clearance",
                coverage + ":" + surface,
                query.signed_distance_m,
                0 if allowed else threshold.clearance_m,
                "m",
                distance=True,
                allowance=threshold.seat_penetration_m if allowed else 0,
                query=query,
                policy="seat-top-v1" if allowed else "free-space-v1",
            )
            if coverage == "payload":
                add(
                    "forbidden-contact",
                    "geometry:" + surface,
                    query.signed_distance_m,
                    0,
                    "m",
                    distance=True,
                    closed=True,
                    query=query,
                    applicable=not allowed,
                    reason="permitted seat top" if allowed else "",
                    policy="seat-top-v1" if allowed else "forbidden-v1",
                )
        candidates = tuple(c for c in contact.contacts or () if c.surface == surface)
        forbidden = tuple(
            c for c in candidates if not (permitted and _top_point(c, geometry))
        )
        add(
            "forbidden-contact",
            "native:" + surface,
            min((c.signed_distance_m for c in forbidden), default=None),
            0,
            "m",
            distance=True,
            closed=True,
            native=True,
            available=contact.contacts is not None,
            applicable=bool(forbidden),
            reason="no ordinary force stage"
            if contact.contacts is None
            else "no forbidden candidate"
            if not forbidden
            else "",
            policy="forbidden-native-v1",
        )
    for zone in sorted(config.zones, key=lambda z: z.name):
        for coverage in ("payload", "rigging"):
            query = (
                box_distance(payload, zone.geometry)
                if coverage == "payload"
                else capsule_distance(
                    a.anchor_position_world_m,
                    a.position_world_m,
                    config.rigging.radius_m,
                    zone.geometry,
                )
            )
            add(
                "zone:" + zone.name,
                coverage,
                query.signed_distance_m,
                zone.clearance_m,
                "m",
                distance=True,
                closed=True,
                query=query,
                policy="closed-static-zone-v1",
            )

    landings = list(previous.landings) if previous else []
    new_landings = {}
    previous_points = previous.contact.contacts if previous else None
    for surface in _SURFACES:
        loaded = tuple(
            sorted(
                (
                    c
                    for c in contact.contacts or ()
                    if c.surface == surface
                    and c.constraint_active
                    and c.normal_force_n > 0
                ),
                key=lambda c: c.native_index,
            )
        )
        was_loaded = any(
            c.surface == surface and c.constraint_active and c.normal_force_n > 0
            for c in previous_points or ()
        )
        landing = None
        if loaded and not was_loaded:
            normal = max(loaded, key=lambda c: max(0, -c.relative_normal_velocity_m_s))
            tangent = max(loaded, key=lambda c: c.tangential_speed_m_s)
            if contact.contact_time_s is None:
                raise ValueError("Landing requires an ordinary force-stage time")
            landing = LandingMeasurement(
                len(landings),
                surface,
                (
                    previous.contact.contact_time_s if previous else None,
                    contact.contact_time_s,
                ),
                a.time_s,
                measured_phase,
                permitted and all(_top_point(c, geometry) for c in loaded),
                loaded,
                max(0, -normal.relative_normal_velocity_m_s),
                tangent.tangential_speed_m_s,
                normal.native_index,
                tangent.native_index,
            )
            landings.append(landing)
            new_landings[surface] = landing
        for hazard, speed, limit in (
            (
                "landing-normal",
                landing.maximum_approaching_speed_m_s if landing else None,
                threshold.normal_speed_m_s,
            ),
            (
                "landing-tangent",
                landing.maximum_tangential_speed_m_s if landing else None,
                threshold.tangential_speed_m_s,
            ),
        ):
            add(
                hazard,
                surface,
                speed,
                limit,
                "m/s",
                native=True,
                available=contact.contacts is not None,
                applicable=landing is not None,
                reason="" if landing else "no new positively loaded pair event",
                policy="first-resolved-pair-v1",
            )
    margins.sort(key=lambda m: (m.hazard_id, m.channel_id))

    sweeps = []
    if previous:
        for m in margins:
            if not m.hazard_id.startswith("zone:"):
                continue
            sweep_prior = old[(m.hazard_id, m.channel_id)]
            radius = (
                _norm(geometry.payload_half_extents_m)
                if m.channel_id == "payload"
                else 0
            )
            # A declared global motion tube, using the admitted native Euler
            # endpoint speed/angular bounds plus 1 um for transfer/normalisation.
            bound = (0.3 + 5 * radius) * max(
                dt, contact.native_time_step_s or dt
            ) + 1e-6
            if m.value is None or sweep_prior.value is None:
                raise ValueError("Missing zone margin")
            lower = max(sweep_prior.value, m.value) - bound
            upper = min(sweep_prior.value, m.value) + bound
            classification = (
                "clear"
                if lower > 0
                else "occupied"
                if upper < 0
                else "possible-crossing"
            )
            sweeps.append(
                ZoneSweep(
                    m.hazard_id,
                    m.channel_id,
                    (previous.contact.wind.actuation.time_s, a.time_s),
                    bound,
                    classification,
                    lower,
                    upper,
                )
            )

    events = list(previous.events) if previous else []
    for m in margins:
        key = (m.hazard_id, m.channel_id)
        prior = old.get(key)
        instantaneous = m.hazard_id.startswith("landing-")
        contact_context = (
            new_landings[m.channel_id].points
            if instantaneous and m.channel_id in new_landings
            else tuple(
                c
                for c in contact.contacts or ()
                if c.surface == m.channel_id.removeprefix("native:")
            )
            if m.stage == "native-force" and m.hazard_id == "forbidden-contact"
            else ()
        )
        index = next(
            (
                i
                for i, e in enumerate(events)
                if (e.hazard_id, e.channel_id) == key and e.is_open
            ),
            None,
        )
        if (
            previous
            and index is not None
            and m.stage == "endpoint"
            and prior
            and prior.violating
        ):
            e = events[index]
            events[index] = replace(e, exposure_s=(e.exposure_s or 0) + dt)
        if m.violating:
            if m.time_s is None:
                raise ValueError("Violating margin requires a measurement time")
            if index is None:
                index = len(events)
                onset = (
                    new_landings[m.channel_id].onset_bracket_s
                    if instantaneous
                    else (prior.time_s if prior else None, m.time_s)
                )
                kind = (
                    "landing"
                    if instantaneous
                    else "policy-crossing"
                    if m.policy_changed
                    else "zone-entry"
                    if m.hazard_id.startswith("zone:")
                    else "collision"
                    if m.hazard_id == "forbidden-contact"
                    else "threshold-crossing"
                )
                events.append(
                    SafetyEvent(
                        index,
                        *key,
                        kind,
                        onset,
                        None,
                        prior,
                        m,
                        m,
                        m,
                        None,
                        None if instantaneous else 0.0,
                        not instantaneous,
                        new_landings[m.channel_id].index if instantaneous else None,
                        contact_context,
                        contact_context,
                    )
                )
            event = events[index]
            duration = event.exposure_s
            if previous and m.stage == "native-force" and not instantaneous:
                duration = (duration or 0) + dt
            events[index] = replace(
                event,
                last=m,
                minimum=m
                if m.value is not None
                and event.minimum.value is not None
                and m.value < event.minimum.value
                else event.minimum,
                exposure_s=duration,
                extremum_contact_points=contact_context
                if m.value is not None
                and event.minimum.value is not None
                and m.value < event.minimum.value
                else event.extremum_contact_points,
            )
        elif index is not None and m.available:
            event = events[index]
            if m.time_s is None or event.last.time_s is None:
                raise ValueError("Removal requires a stage clock")
            events[index] = replace(
                event,
                is_open=False,
                removal=m,
                removal_bracket_s=(event.last.time_s, m.time_s),
            )

    assessments = []
    prior_assessments = (
        {x.hazard_id: x for x in previous.assessments} if previous else {}
    )
    for declaration in sorted(hazard_declarations(config), key=lambda h: h.hazard_id):
        name = declaration.hazard_id
        channels = [m for m in margins if m.hazard_id == name]
        old_assessment = prior_assessments.get(name)
        minimum = old_assessment.minimum if old_assessment else None
        for m in channels:
            if m.value is not None and (
                minimum is None or minimum.value is None or m.value < minimum.value
            ):
                minimum = m
        violated = bool(old_assessment and old_assessment.violated) or any(
            m.violating for m in channels
        )
        applicable = minimum is not None
        exposure = None
        complete = a.step_index == config.contact.wind.actuation.steps
        if not name.startswith("landing-"):
            is_zone = name.startswith("zone:")
            exposure = (
                old_assessment.exposure
                if old_assessment
                else SafetyExposure(
                    continuous_lower_s=0.0 if is_zone else None,
                    continuous_upper_s=0.0 if is_zone else None,
                )
            )
            if exposure is None:
                raise ValueError("Missing continuous hazard exposure history")
            if previous:
                active = any(
                    (
                        m
                        if m.stage == "native-force"
                        else old[(m.hazard_id, m.channel_id)]
                    ).violating
                    for m in channels
                )
                duration = exposure.continuous_s + dt if active else 0.0
                ongoing = duration if any(m.violating for m in channels) else 0.0
                zs = [s for s in sweeps if s.hazard_id == name]
                lower = any(s.classification == "occupied" for s in zs)
                upper = any(s.classification != "clear" for s in zs)
                exposure = replace(
                    exposure,
                    sampled_s=exposure.sampled_s + (dt if active else 0),
                    continuous_s=ongoing,
                    maximum_continuous_s=max(exposure.maximum_continuous_s, duration),
                    observed_duration_s=exposure.observed_duration_s + dt,
                    continuous_lower_s=(exposure.continuous_lower_s or 0)
                    + (dt if lower else 0)
                    if is_zone
                    else None,
                    continuous_upper_s=(exposure.continuous_upper_s or 0)
                    + (dt if upper else 0)
                    if is_zone
                    else None,
                    unresolved_duration_s=exposure.unresolved_duration_s
                    + (dt if upper and not lower else 0),
                )
            complete = complete and exposure.unresolved_duration_s == 0
        outcome = (
            "violation"
            if violated
            else "no violation"
            if complete and applicable
            else None
        )
        assessments.append(
            HazardAssessment(
                name,
                outcome,
                violated,
                applicable,
                complete,
                minimum,
                sum(e.hazard_id == name for e in events),
                exposure,
                max(
                    (
                        m.time_s
                        for m in channels
                        if m.available and m.time_s is not None
                    ),
                    default=None,
                ),
                max(0.0, -minimum.raw_quantity)
                if name.startswith("zone:")
                and minimum is not None
                and minimum.raw_quantity is not None
                else None,
            )
        )
    result = SafetySample(
        contact,
        native_time_s,
        payload,
        a.anchor_position_world_m,
        a.position_world_m,
        phase,
        permission,
        swing,
        tuple(margins),
        tuple(landings),
        tuple(events),
        tuple(sweeps),
        tuple(assessments),
        "completed"
        if a.step_index == config.contact.wind.actuation.steps
        else "running",
    )
    _check_finite(asdict(result))
    return result
