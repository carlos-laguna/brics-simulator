"""Declared, measurement-only S0 contracts for bounded suspended-load placement.

This module has no native handles or authority to step, modify or enforce physics.
Thresholds are illustrative assumptions. Public data use SI and world XYZ; rotations
are scalar-first, local-to-world. See docs/examples/suspension-safety.md.
"""

import re
from dataclasses import dataclass, field
from math import atan2, hypot, isfinite

from brics._placement_geometry import BoxGeometry as BoxGeometry  # noqa: PLC0414 -- public typed re-export
from brics._placement_geometry import GeometryQuery as GeometryQuery  # noqa: PLC0414 -- public typed re-export
from brics._placement_geometry import (
    Vector,
    _dot,
    _norm,
    _scale,
    _sub,
    _tuple,
)
from brics._validation import _real_float
from brics.examples.contact import (
    ContactConfig,
    ContactPoint,
    ContactSample,
    contact_reference,
)

METRIC_VERSION = "placement-s0-v1"
ASSUMED_PROVENANCE = (
    "Assumed illustrative placement S0 v1; uncalibrated, no standard or rated limit"
)


def _nonnegative(value: float, name: str, maximum: float = 1.0) -> float:
    value = _real_float(value, name)
    if not isfinite(value) or not 0 <= value <= maximum:
        raise ValueError(f"{name} must be finite and in [0, {maximum}]")
    return value


def _provenance(value: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError("provenance must be non-empty text")


@dataclass(frozen=True, slots=True)
class SafetyThresholds:
    """Illustrative thresholds, separate from physical guards and task tolerances.

    Attributes:
        normal_speed_m_s: Maximum approaching normal speed at first resolved points.
        tangential_speed_m_s: Independent maximum tangential speed at those points.
        clearance_m: Free-space distance buffer for each payload/rigging fixture pair.
        seat_penetration_m: Numerical penetration allowed only at the permitted top.
        swing_angle_rad: Maximum polar line angle from world downward vertical.
        swing_rate_rad_s: Maximum total line-direction rate, including azimuth.
        provenance: Source/rationale recorded with every declaration.

    Each value is finite in [0,1] in its unit. Equality satisfies these thresholds.
    Changing values changes compatibility, never physics. Representation is v1.
    """

    normal_speed_m_s: float = 0.03
    tangential_speed_m_s: float = 0.08
    clearance_m: float = 0.001
    seat_penetration_m: float = 0.0005
    swing_angle_rad: float = 0.025
    swing_rate_rad_s: float = 0.04
    provenance: str = ASSUMED_PROVENANCE

    def __post_init__(self) -> None:
        for name in (
            "normal_speed_m_s",
            "tangential_speed_m_s",
            "clearance_m",
            "seat_penetration_m",
            "swing_angle_rad",
            "swing_rate_rad_s",
        ):
            object.__setattr__(self, name, _nonnegative(getattr(self, name), name))
        _provenance(self.provenance)


@dataclass(frozen=True, slots=True)
class RiggingProxy:
    """Measurement-only straight taut capsule between both actual COM attachments.

    Attributes:
        radius_m: Assumed radius in [0,.01] m, including hemispherical end caps.
        provenance: Source of this geometric assumption.

    No attachment region is excluded against fixtures/zones. Self-distance against
    payload/support is not a channel. This proxy adds no cable collision or dynamics.
    """

    radius_m: float = 0.002
    provenance: str = "Assumed 2 mm radius straight taut rigging measurement proxy; not a physical cable"

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "radius_m", _nonnegative(self.radius_m, "radius_m", 0.01)
        )
        _provenance(self.provenance)


@dataclass(frozen=True, slots=True)
class ExclusionZone:
    """Always-active closed static evaluator box, with no physical collision body.

    Attributes:
        name: Stable lowercase identifier, unique in this episode.
        geometry: World box within +/-2 m, half extents from 1 micrometre to 2 m.
        clearance_m: Non-negative dilation buffer, at most .1 m. Equality is inside.
        provenance: Source of geometry and buffer, distinct from equipment ratings.
    """

    name: str
    geometry: BoxGeometry
    clearance_m: float = 0.0
    provenance: str = ASSUMED_PROVENANCE

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not re.fullmatch(
            r"[a-z][a-z0-9-]{0,39}", self.name
        ):
            raise ValueError("Zone name must be a stable lowercase identifier")
        if not isinstance(self.geometry, BoxGeometry):
            raise TypeError("geometry must be a BoxGeometry")
        if any(abs(v) > 2 for v in self.geometry.centre_world_m) or any(
            not 1e-6 <= v <= 2 for v in self.geometry.half_extents_m
        ):
            raise ValueError("Zone geometry is outside the bounded measurement range")
        object.__setattr__(
            self, "clearance_m", _nonnegative(self.clearance_m, "clearance_m", 0.1)
        )
        _provenance(self.provenance)


@dataclass(frozen=True, slots=True)
class SafetyConfig:
    """One contact episode and immutable S0 measurement declarations.

    Attributes:
        contact: Unchanged PR 6 physical configuration, original commands/wind/budget.
        thresholds: Assumed threshold preset, never an actuator or force policy.
        zones: Up to four static boxes; empty means zones are explicitly undeclared.
        rigging: Complete straight capsule proxy; support geometry remains uncovered.

    Only the existing taut box/tray family is supported. Validation has no optional
    engine or output side effects. Definitions/phase/exposure versions are fixed v1.
    """

    contact: ContactConfig = field(default_factory=contact_reference)
    thresholds: SafetyThresholds = field(default_factory=SafetyThresholds)
    zones: tuple[ExclusionZone, ...] = field(
        default_factory=lambda: (
            ExclusionZone("side", BoxGeometry((0.2, 0, -0.5), (0.025, 0.1, 0.5))),
        )
    )
    rigging: RiggingProxy = field(default_factory=RiggingProxy)

    def __post_init__(self) -> None:
        for name, cls in (
            ("contact", ContactConfig),
            ("thresholds", SafetyThresholds),
            ("rigging", RiggingProxy),
        ):
            if not isinstance(getattr(self, name), cls):
                raise TypeError(f"{name} must be a {cls.__name__}")
        if not isinstance(self.zones, tuple) or any(
            not isinstance(z, ExclusionZone) for z in self.zones
        ):
            raise TypeError("zones must be a tuple of ExclusionZone values")
        if len(self.zones) > 4 or len({z.name for z in self.zones}) != len(self.zones):
            raise ValueError("At most four zones with unique names are supported")


@dataclass(frozen=True, slots=True)
class HazardDeclaration:
    """Stable identity, type, metric version, provenance and explicit coverage."""

    hazard_id: str
    kind: str
    version: str
    provenance: str
    coverage: str
    boundary_rule: str


def hazard_declarations(config: SafetyConfig) -> tuple[HazardDeclaration, ...]:
    """Return the small explicit hazard set for this immutable placement config."""
    if not isinstance(config, SafetyConfig):
        raise TypeError("config must be a SafetyConfig")
    result = []
    for name, kind, coverage in (
        (
            "landing-normal",
            "landing-speed",
            "all first positively loaded native payload/fixture points, including permitted seat",
        ),
        (
            "landing-tangent",
            "landing-speed",
            "same actual first points, independent tangential speed",
        ),
        (
            "clearance",
            "clearance",
            "full compiled payload box and declared rigging capsule against five fixture boxes; causal seat-top allowance",
        ),
        (
            "forbidden-contact",
            "collision",
            "five native payload/fixture pairs; rims and floor sides/underside forbidden",
        ),
        ("swing-angle", "swing", "actual COM-to-COM attachment line polar angle"),
        (
            "swing-rate",
            "swing",
            "actual attachment line total direction rate, not body rotation",
        ),
    ):
        result.append(
            HazardDeclaration(
                name,
                kind,
                METRIC_VERSION,
                config.thresholds.provenance,
                coverage,
                "margin <= 0" if kind == "collision" else "margin < 0",
            )
        )
    result.extend(
        HazardDeclaration(
            "zone:" + z.name,
            "exclusion-zone",
            METRIC_VERSION,
            z.provenance,
            "full compiled payload box and complete rigging capsule; support uncovered",
            "margin <= 0",
        )
        for z in sorted(config.zones, key=lambda z: z.name)
    )
    return tuple(result)


@dataclass(frozen=True, slots=True)
class SwingMeasurement:
    """Polar angle and total direction speed, defined even at vertical alignment.

    Direction is anchor-to-payload, world XYZ. Direction derivative has units s^-1;
    its norm is the angular speed in rad/s and includes azimuthal motion. It is not
    the polar-angle derivative or payload body angular velocity.
    """

    polar_angle_rad: float
    line_direction_rate_rad_s: float
    direction_world: Vector
    direction_rate_world_s_inv: Vector


def measure_swing(
    anchor_world_m: Vector,
    payload_world_m: Vector,
    anchor_velocity_world_m_s: Vector,
    payload_velocity_world_m_s: Vector,
) -> SwingMeasurement:
    """Measure realised line direction and rate, including the moving support.

    Args:
        anchor_world_m: Actual support attachment position, world metres.
        payload_world_m: Actual payload attachment position, world metres.
        anchor_velocity_world_m_s: Actual attachment velocity, world m/s.
        payload_velocity_world_m_s: Actual attachment velocity, world m/s.

    Zero length/non-finite input fails. Pure radial motion gives zero direction
    rate; vertical alignment with lateral motion remains finite and non-zero.
    """
    for name, values in (
        ("anchor", anchor_world_m),
        ("payload", payload_world_m),
        ("anchor velocity", anchor_velocity_world_m_s),
        ("payload velocity", payload_velocity_world_m_s),
    ):
        _tuple(values, 3, name)
    r = _sub(payload_world_m, anchor_world_m)
    length = _norm(r)
    if length <= 0:
        raise ValueError("Swing requires a non-zero attachment separation")
    n = _scale(r, 1 / length)
    velocity = _sub(payload_velocity_world_m_s, anchor_velocity_world_m_s)
    derivative = _scale(_sub(velocity, _scale(n, _dot(n, velocity))), 1 / length)
    return SwingMeasurement(
        atan2(hypot(r[0], r[1]), -r[2]), _norm(derivative), n, derivative
    )


@dataclass(frozen=True, slots=True)
class SafetyMargin:
    """One physics-rate channel, with raw data separate from policy and availability.

    A positive value satisfies the declared boundary rule; zero violates only closed
    zone/collision boundaries. None is unavailable/inapplicable, never a safe zero.
    Geometric raw quantity and margin round separately after applying the relevant
    offsets. Subtracting the threshold from a rounded raw value can lose the sign.
    Geometry witnesses use metres/world XYZ. Stage is endpoint or native-force;
    measurement time and reporting boundary are distinct. Numerical uncertainty
    qualifies geometry and never moves a physical threshold.
    """

    hazard_id: str
    channel_id: str
    value: float | None
    units: str
    raw_quantity: float | None
    threshold: float
    allowance_m: float
    available: bool
    applicable: bool
    reason: str
    violating: bool | None
    time_s: float | None
    reporting_time_s: float
    native_time_s: float | None
    stage: str
    phase: str
    policy_id: str
    policy_changed: bool
    geometry: "GeometryQuery | None"
    numerical_uncertainty: float
    version: str = METRIC_VERSION


@dataclass(frozen=True, slots=True)
class LandingMeasurement:
    """First positively loaded pair observation; new points do not restart a pair.

    Points are actual native records at the preceding force stage, ordered by local
    native index. Approaching speed is max(0,-relative normal velocity). Maxima have
    separate witnesses; deterministic ties retain the first native index. Re-contact
    after any unloaded interval creates another record, including permitted seats.
    """

    index: int
    surface: str
    onset_bracket_s: tuple[float | None, float]
    reporting_time_s: float
    phase: str
    permitted: bool
    points: "tuple[ContactPoint, ...]"
    maximum_approaching_speed_m_s: float
    maximum_tangential_speed_m_s: float
    normal_witness_native_index: int
    tangential_witness_native_index: int
    version: str = METRIC_VERSION


@dataclass(frozen=True, slots=True)
class SafetyEvent:
    """One unsmoothed channel violation; instantaneous landings have no exposure.

    Brackets use consecutive observations of that channel's stage. Initial onset
    has no preceding time. Removal ends an event even after one violating sample;
    re-entry starts a new ID. Open final events remain open. Extrema retain their
    original witness/context. Concurrent channel durations must not be added to
    obtain hazard exposure; assessments separately take the interval union.
    """

    event_index: int
    hazard_id: str
    channel_id: str
    event_type: str
    onset_bracket_s: tuple[float | None, float]
    removal_bracket_s: tuple[float, float] | None
    preceding: SafetyMargin | None
    first: SafetyMargin
    last: SafetyMargin
    minimum: SafetyMargin
    removal: SafetyMargin | None
    exposure_s: float | None
    is_open: bool
    landing_index: int | None = None
    first_contact_points: tuple[ContactPoint, ...] = ()
    extremum_contact_points: tuple[ContactPoint, ...] = ()
    version: str = METRIC_VERSION


@dataclass(frozen=True, slots=True)
class SafetyExposure:
    """Sampled exposure in seconds over one hazard's completed intervals.

    Count an interval once if any applicable channel violates at its left
    endpoint or at its native force stage reported at the right endpoint.
    Boundary zero has no duration. The final endpoint adds no extra interval.

    sampled_s totals active intervals. continuous_s measures the consecutive
    active intervals ending at the latest completed interval, even if all
    events have closed. Only an inactive interval breaks the run.
    maximum_continuous_s retains the longest such run. observed_duration_s
    covers all assessed intervals, including inactive ones.

    Only zones have continuous_lower_s and continuous_upper_s bounds on
    occupancy under the motion tube. unresolved_duration_s records uncertainty
    within the assessed prefix. No duration includes an unobserved remainder.
    """

    sampled_s: float = 0.0
    continuous_s: float = 0.0
    maximum_continuous_s: float = 0.0
    observed_duration_s: float = 0.0
    continuous_lower_s: float | None = None
    continuous_upper_s: float | None = None
    unresolved_duration_s: float = 0.0
    definition: str = "endpoint-left-hold/native-interval-union-v1"


@dataclass(frozen=True, slots=True)
class HazardAssessment:
    """Separate evidence, violation history and completeness for one declared hazard.

    Outcome is no violation or violation only under this declared simulated metric;
    None means not applicable or insufficient observation. Failed/unsupported
    execution is separately recorded and makes completeness false. Earlier known
    violations and exposure never disappear when measurement stops.
    """

    hazard_id: str
    outcome: str | None
    violated: bool
    applicable: bool
    complete: bool
    minimum: SafetyMargin | None
    event_count: int
    exposure: SafetyExposure | None
    observation_end_s: float | None
    maximum_penetration_m: float | None = None


@dataclass(frozen=True, slots=True)
class ZoneSweep:
    """A conservative per-interval geometric tube, not temporal contact CCD.

    interval_s gives consecutive endpoints on the original declared grid.
    motion_bound_m uses the longer of the declared timestep and the copied
    native integration step for this interval. Exposure counts the declared step.

    Clear/occupied certify the whole interval under the declared motion bound;
    possible-crossing includes unresolved grazing and known sampled transitions.
    It does not assert a continuous intersection or an interpolated crossing time.
    """

    hazard_id: str
    channel_id: str
    interval_s: tuple[float, float]
    motion_bound_m: float
    classification: str
    lower_margin_bound_m: float
    upper_margin_bound_m: float


@dataclass(frozen=True, slots=True)
class SafetySample:
    """Completed physical observation plus immutable evaluator history, exactly once.

    Phase/seat_permission are causal decisions for the next interval; each margin
    retains the phase that actually evaluated it. Payload and rigging poses describe
    this endpoint. Landings/events retain full prefix history; repeated reads do not
    update it. Native time is accumulated engine time, distinct from the integer grid.
    """

    contact: "ContactSample"
    native_time_s: float
    payload_geometry: BoxGeometry
    rigging_start_world_m: Vector
    rigging_end_world_m: Vector
    phase: str
    seat_permission: bool
    swing: SwingMeasurement
    margins: tuple[SafetyMargin, ...]
    landings: tuple[LandingMeasurement, ...]
    events: tuple[SafetyEvent, ...]
    sweeps: tuple[ZoneSweep, ...]
    assessments: tuple[HazardAssessment, ...]
    execution_status: str
    version: str = METRIC_VERSION
