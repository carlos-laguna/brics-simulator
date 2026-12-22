"""Independent design values for the single pose, in SI and local-to-world wxyz."""

import math
from dataclasses import dataclass

type Vec3 = tuple[float, float, float]
type Quat = tuple[float, float, float, float]

TOLERANCE = 5e-6
IDENTITY = (1, 0, 0, 0)
MOUNT = (0, 0, 1.98)
SEAT = (0.04, 0, 1.60)
EYE = (0.49, 0, 1.00)


@dataclass(frozen=True)
class Body:
    """Uniform box about its local centre of mass, with body-aligned principal axes."""

    position_world_m: Vec3
    rotation_world_wxyz: Quat
    size_m: Vec3
    mass_kg: float
    centre_body_m: Vec3
    inertia_body_kg_m2: Vec3


HOOK = "/Lift/Rig/Hook"
BLOCK = "/Lift/Block"
BODIES = {
    HOOK: Body(
        (0, 0, 1.8),
        IDENTITY,
        (0.36, 0.12, 0.42),
        2,
        (0.04, 0, -0.03),
        (0.0318, 0.051, 0.024),
    ),
    BLOCK: Body(
        (0.43, 0, 0.8),
        (0.7071067811865476, 0, 0, 0.7071067811865476),
        (0.48, 0.72, 0.30),
        12,
        (0, 0, 0),
        (0.6084, 0.3204, 0.7488),
    ),
}


def check_values(
    name: str, actual: tuple[float, ...], expected: tuple[float, ...]
) -> None:
    """Raise ValueError for a non-finite or out-of-budget component of a named value."""
    if len(actual) != len(expected) or any(
        not math.isclose(a, b, rel_tol=0, abs_tol=TOLERANCE)
        for a, b in zip(actual, expected)
    ):
        raise ValueError(f"{name} expected {expected}, got {actual}")


def check_sling(seat_m: Vec3, eye_m: Vec3, minimum_m: float, maximum_m: float) -> None:
    """Check the ordered world pin centres and distance bounds in metres.

    A finite negative minimum denotes a disabled lower bound. Raise ValueError
    for a misplaced pin, wrong span or change to the upper-only constraint.
    """
    check_values("Seat world", seat_m, SEAT)
    check_values("Eye world", eye_m, EYE)
    check_values("Sling span", (math.dist(seat_m, eye_m),), (0.75,))
    if not math.isfinite(minimum_m) or minimum_m >= 0:
        raise ValueError(f"Sling minimum must be disabled, got {minimum_m}")
    check_values("Sling maximum", (maximum_m,), (0.75,))
