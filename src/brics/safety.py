"""Declared, measurement-only S0 contracts for bounded suspended-load placement.

This module has no native handles or authority to step, modify or enforce physics.
Thresholds are illustrative assumptions. Public data use SI and world XYZ; rotations
are scalar-first, local-to-world. See docs/examples/suspension-safety.md.
"""

import re
from dataclasses import dataclass, field
from math import atan2, hypot, isfinite

from brics._placement_geometry import BoxGeometry as BoxGeometry  # noqa: PLC0414 -- public typed re-export
from brics._placement_geometry import Vector, _dot, _norm, _scale, _sub, _tuple
from brics._validation import _real_float
from brics.examples.contact import ContactConfig, contact_reference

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
