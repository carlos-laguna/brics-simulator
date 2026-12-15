"""Measured restoration coverage from copied placement observations only."""

from collections.abc import Sequence
from dataclasses import asdict, dataclass
from typing import Literal

from brics.examples.contact import ContactSample, _check_finite
from brics.safety import SafetySample

_Sample = ContactSample | SafetySample


@dataclass(frozen=True, slots=True)
class RestorationWitness:
    """Both cached values at absolute reporting boundaries.

    Values retain their sample units and frames. Input and contact observations
    at step i belong to interval i-1. None denotes missing or inapplicable data.
    """

    reference_step: int
    destination_step: int
    reference: object
    destination: object


@dataclass(frozen=True, slots=True)
class QuantityComparison:
    """Count paired observations and retain separate value and availability changes."""

    compared_rows: int
    first_difference: RestorationWitness | None
    first_availability_difference: RestorationWitness | None


@dataclass(frozen=True, slots=True)
class RestorationComparison:
    """Compare consecutive cached rows starting at the two named absolute steps.

    Identical rows count complete record equality including labels and missing
    fields. Only pairs of available values contribute to a quantity comparison.
    """

    reference_start_step: int
    destination_start_step: int
    sample_count: int
    identical_rows: int
    quantities: dict[str, QuantityComparison]


@dataclass(frozen=True, slots=True)
class RestorationEvidence:
    """Diagnostic coverage independent of replay and restored equality.

    Attributes:
        physical_divergence: Whether a driven history changed a native input,
            motion or load at a matched step. Fresh scenes request no drive.
        matched: Source and driven destination from zero through the destination
            endpoint, or None for a fresh scene.
        before_restore: Captured row versus the live cache about to be replaced.
            Ages can differ. This comparison never establishes divergence.
        version: Definition of these observations, independent of snapshot format.
    """

    physical_divergence: Literal["not-requested", "unexercised", "observed"]
    matched: RestorationComparison | None
    before_restore: RestorationComparison
    version: int = 1


# Only paired measurements from these channels establish physical divergence.
_MOTION = (
    "position_world_m",
    "velocity_world_m_s",
    "angular_velocity_world_rad_s",
    "anchor_position_world_m",
    "anchor_velocity_world_m_s",
    "joint_position_m",
    "joint_velocity_m_s",
)
_NATIVE = ("native_input_m_s", "actuator_effort_n", "tension_n", "joint_limit_force_n")
_PHYSICAL = (
    *_MOTION,
    *_NATIVE,
    "canonical_rotation_world_wxyz",
    "native_wind_force_world_n",
    "normal_loads_n",
)


def _contact_observations(contact: ContactSample) -> dict[str, object]:
    wind = contact.wind
    servo = wind.actuation
    rotation = servo.rotation_world_wxyz
    points = contact.contacts
    loads: dict[str, float] = {}
    if points is not None:
        for point in points:
            if point.constraint_active and point.normal_force_n > 0:
                loads[point.surface] = (
                    loads.get(point.surface, 0.0) + point.normal_force_n
                )
    return {
        **{key: getattr(servo, key) for key in (*_MOTION, *_NATIVE)},
        # Keep the sign-sensitive record. Only the common representative of
        # q and -q can witness a change of orientation independently of sign.
        "rotation_world_wxyz": rotation,
        "canonical_rotation_world_wxyz": max(rotation, tuple(-x for x in rotation)),
        "requested_velocity_z_world_m_s": servo.requested_velocity_z_world_m_s,
        "applied_velocity_z_world_m_s": servo.applied_velocity_z_world_m_s,
        "request_step_index": servo.request_step_index,
        "schedule_index": servo.schedule_index,
        "wind_phase": wind.wind_phase,
        "requested_wind_force_world_n": wind.requested_wind_force_world_n,
        "applied_wind_force_world_n": wind.applied_wind_force_world_n,
        "newton_wind_force_world_n": wind.newton_wind_force_world_n,
        "native_wind_force_world_n": wind.native_wind_force_world_n,
        "contacts": points,
        "active_surfaces": None
        if points is None
        else tuple(sorted({p.surface for p in points if p.constraint_active})),
        "loaded_surfaces": None if points is None else tuple(sorted(loads)),
        "normal_loads_n": None if points is None else loads,
        "open_contact_events": tuple(
            (e.surface, e.event_index, e.onset_bracket_s)
            for e in contact.events
            if e.is_open
        ),
        "contact_events": contact.events,
        "seating_dwell_s": contact.seating_dwell_s,
        "contact_phase": contact.phase,
        "outcome": contact.outcome,
    }


def _step(row: _Sample) -> int:
    contact = row.contact if isinstance(row, SafetySample) else row
    return contact.wind.actuation.step_index


def _observations(row: _Sample) -> dict[str, object]:
    if isinstance(row, ContactSample):
        return _contact_observations(row)
    values = _contact_observations(row.contact)
    values.update(
        phase=row.phase, seat_permission=row.seat_permission, landings=row.landings
    )
    for assessment in row.assessments:
        hazard = assessment.hazard_id
        events = tuple(e for e in row.events if e.hazard_id == hazard)
        # Current applicable channels can change without a new minimum or
        # event. Keep units and decisions, excluding clocks from this view.
        values[f"{hazard}.margins"] = (
            tuple(
                (m.channel_id, m.value, m.units, m.violating)
                for m in row.margins
                if m.hazard_id == hazard
                and m.available
                and m.applicable
                and m.value is not None
            )
            or None
        )
        values[f"{hazard}.open_events"] = tuple(
            (e.channel_id, e.event_index, e.onset_bracket_s)
            for e in events
            if e.is_open
        )
        values[f"{hazard}.events"] = events
        values[f"{hazard}.violated"] = assessment.violated
        values[f"{hazard}.applicable"] = assessment.applicable
        values[f"{hazard}.complete"] = assessment.complete
        values[f"{hazard}.minimum"] = assessment.minimum
        values[f"{hazard}.maximum_penetration_m"] = assessment.maximum_penetration_m
        values[f"{hazard}.exposure"] = assessment.exposure
    return values


def _compare(
    reference: Sequence[_Sample], destination: Sequence[_Sample]
) -> RestorationComparison:
    counts: dict[str, int] = {}
    differences: dict[str, RestorationWitness] = {}
    availability: dict[str, RestorationWitness] = {}
    identical = 0
    for left, right in zip(reference, destination, strict=True):
        identical += left == right
        a, b = _observations(left), _observations(right)
        for key, x in a.items():
            y = b[key]
            paired = x is not None and y is not None
            counts[key] = counts.get(key, 0) + paired
            witnesses = differences if paired else availability
            if key not in witnesses and x != y:
                witnesses[key] = RestorationWitness(
                    _step(left),
                    _step(right),
                    x,
                    y,
                )
    return RestorationComparison(
        _step(reference[0]),
        _step(destination[0]),
        len(reference),
        identical,
        {
            key: QuantityComparison(count, differences.get(key), availability.get(key))
            for key, count in counts.items()
        },
    )


def _measure_restoration(
    reference: Sequence[_Sample],
    captured: _Sample,
    destination: Sequence[_Sample],
    *,
    driven: bool = True,
) -> RestorationEvidence:
    """Measure copied observations without stepping, refreshing or re-evaluating."""
    for i, row in enumerate(destination):
        if _step(row) != i or _step(reference[i]) != i:
            raise ValueError(
                "Expected consecutive absolute restoration steps from zero"
            )
        _check_finite(asdict(row))
    before = _compare([captured], [destination[-1]])
    if not driven:
        return RestorationEvidence("not-requested", None, before)
    matched = _compare(reference[: len(destination)], destination)
    changed = any(matched.quantities[key].first_difference for key in _PHYSICAL)
    return RestorationEvidence(
        "observed" if changed else "unexercised", matched, before
    )
