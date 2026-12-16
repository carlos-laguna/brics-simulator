"""Engine-free declarations and independently derived swing definitions."""

from dataclasses import replace
from math import atan2, sqrt

import pytest

from brics.examples.safety import backend_description
from brics.safety import (
    BoxGeometry,
    ExclusionZone,
    RiggingProxy,
    SafetyConfig,
    SafetyThresholds,
    hazard_declarations,
    measure_swing,
)


def test_defaults_declare_assumptions_and_distinct_hazards() -> None:
    config = SafetyConfig()
    assert config.thresholds.normal_speed_m_s == 0.03
    assert config.thresholds.tangential_speed_m_s == 0.08
    assert config.thresholds.clearance_m == 0.001
    assert config.thresholds.seat_penetration_m == 0.0005
    assert config.thresholds.swing_angle_rad == 0.025
    assert config.thresholds.swing_rate_rad_s == 0.04
    assert config.rigging.radius_m == 0.002
    hazards = hazard_declarations(config)
    assert len({h.hazard_id for h in hazards}) == len(hazards)
    assert {h.kind for h in hazards} == {
        "landing-speed",
        "clearance",
        "collision",
        "swing",
        "exclusion-zone",
    }
    assert all(h.version == "placement-s0-v1" and h.provenance for h in hazards)


def test_sweep_description_defines_the_duration_and_both_motion_bounds() -> None:
    sweep = backend_description(SafetyConfig())["safety"]["sweep"]
    assert isinstance(sweep, str)
    assert (
        "h = max(declared time_step_s, copied native_time_step_s) in seconds" in sweep
    )
    assert "R = norm(payload_geometry.half_extents_m) in metres" in sweep
    assert "payload (0.3 m/s + 5 rad/s * R) * h + 1e-6 m" in sweep
    assert "rigging 0.3 m/s * h + 1e-6 m" in sweep


@pytest.mark.parametrize(
    "name",
    [
        "normal_speed_m_s",
        "tangential_speed_m_s",
        "clearance_m",
        "seat_penetration_m",
        "swing_angle_rad",
        "swing_rate_rad_s",
    ],
)
@pytest.mark.parametrize("value", [-1, float("nan"), float("inf"), True, "0.01"])
def test_invalid_thresholds_are_rejected(name: str, value: object) -> None:
    with pytest.raises((ValueError, TypeError)):
        SafetyThresholds(**{name: value})  # type: ignore[arg-type]


def test_duplicate_zone_ids_and_missing_geometry_fail_before_execution() -> None:
    zone = ExclusionZone("aisle", BoxGeometry())
    with pytest.raises(ValueError, match="unique"):
        SafetyConfig(zones=(zone, zone))
    with pytest.raises(TypeError):
        ExclusionZone("aisle", None)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        ExclusionZone("", BoxGeometry())
    with pytest.raises(ValueError):
        ExclusionZone("aisle", BoxGeometry((3, 0, 0)))
    with pytest.raises(TypeError):
        SafetyConfig(contact=None)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        RiggingProxy(radius_m=-0.1)
    with pytest.raises(ValueError):
        replace(SafetyThresholds(), provenance="")


def test_swing_vertical_alignment_with_lateral_speed_is_finite_and_nonzero() -> None:
    result = measure_swing((0, 0, 0), (0, 0, -2), (0, 0, 0), (0.4, 0.3, 0))
    assert result.polar_angle_rad == 0
    assert result.line_direction_rate_rad_s == 0.25
    assert result.direction_rate_world_s_inv == (0.2, 0.15, 0)


def test_swing_moving_anchor_cancellation_radial_motion_and_azimuth() -> None:
    for velocity in ((0, 0, 0), (0.1, 0.2, 0.3)):
        result = measure_swing((1, 2, 3), (1, 2, 2), velocity, velocity)
        assert result.polar_angle_rad == result.line_direction_rate_rad_s == 0
    radial = measure_swing((0, 0, 0), (0.1, 0, -1), (0, 0, 0.2), (0.01, 0, 0.1))
    assert radial.polar_angle_rad == pytest.approx(atan2(0.1, 1))
    assert radial.line_direction_rate_rad_s == pytest.approx(0, abs=1e-15)
    azimuth = measure_swing((0, 0, 0), (0.1, 0, -1), (0, 0, 0), (0, 0.2, 0))
    assert azimuth.line_direction_rate_rad_s == pytest.approx(0.2 / sqrt(1.01))
    opposite = measure_swing((0, 0, 0), (-0.1, 0, -1), (0, 0, 0), (0, -0.2, 0))
    assert opposite.polar_angle_rad == azimuth.polar_angle_rad
    assert opposite.line_direction_rate_rad_s == azimuth.line_direction_rate_rad_s


@pytest.mark.parametrize("position", [(0, 0, 0), (float("nan"), 0, -1)])
def test_swing_rejects_singular_or_nonfinite_line(
    position: tuple[float, float, float],
) -> None:
    with pytest.raises(ValueError):
        measure_swing((0, 0, 0), position, (0, 0, 0), (0, 0, 0))
