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


# Front elevation and depth of the solids after placement, in world metres.
# The two pins and three inclined cylinders use end centres and radii instead.
WORLD_BOUNDS = {
    HOOK + "/Visual/Bow": ((-0.14, -0.033, 1.56), (0.22, 0.033, 1.905)),
    HOOK + "/Visual/Shank": ((-0.039, -0.039, 1.862), (0.039, 0.039, 1.97)),
    HOOK + "/Visual/Collar": ((-0.06, -0.06, 1.905), (0.06, 0.06, 1.952)),
    HOOK + "/Visual/Cap": ((-0.054, -0.054, 1.958), (0.054, 0.054, 1.98)),
    HOOK + "/Visual/PinCap": ((0.027, -0.059, 1.587), (0.053, -0.055, 1.613)),
    BLOCK + "/Visual/Casting": ((0.07, -0.24, 0.65), (0.79, 0.24, 0.95)),
    BLOCK + "/Visual/Band0": ((0.674, -0.243, 0.647), (0.726, 0.243, 0.953)),
    BLOCK + "/Visual/Band1": ((0.134, -0.243, 0.647), (0.186, 0.243, 0.953)),
    BLOCK + "/Visual/Rivet0_0": ((0.688, -0.248, 0.684), (0.712, -0.243, 0.708)),
    BLOCK + "/Visual/Rivet0_1": ((0.688, -0.248, 0.892), (0.712, -0.243, 0.916)),
    BLOCK + "/Visual/Rivet1_0": ((0.148, -0.248, 0.684), (0.172, -0.243, 0.708)),
    BLOCK + "/Visual/Rivet1_1": ((0.148, -0.248, 0.892), (0.172, -0.243, 0.916)),
    BLOCK + "/Visual/Plate": ((0.286, -0.244, 0.755), (0.574, -0.24, 0.845)),
    BLOCK + "/Visual/Mark0": ((0.335, -0.246, 0.778), (0.377, -0.244, 0.822)),
    BLOCK + "/Visual/Mark1": ((0.409, -0.246, 0.778), (0.451, -0.244, 0.822)),
    BLOCK + "/Visual/Mark2": ((0.483, -0.246, 0.778), (0.525, -0.244, 0.822)),
    BLOCK + "/Visual/Foot": ((0.395, -0.08, 0.95), (0.585, 0.08, 0.964)),
    BLOCK + "/Visual/Lug": ((0.436, -0.03, 0.957), (0.544, 0.03, 1.037)),
    BLOCK + "/Visual/PinCap": ((0.477, -0.059, 0.987), (0.503, -0.055, 1.013)),
}

CYLINDERS: dict[str, tuple[Vec3, Vec3, float]] = {
    HOOK + "/Visual/Pin": ((0.04, -0.055, 1.60), (0.04, 0.055, 1.60), 0.024),
    BLOCK + "/Visual/Pin": ((0.49, -0.055, 1.00), (0.49, 0.055, 1.00), 0.024),
    "/Lift/Visual/Line": (SEAT, EYE, 0.012),
    "/Lift/Visual/Upper": ((0.076, 0, 1.552), (0.10975, 0, 1.507), 0.019),
    "/Lift/Visual/Lower": ((0.454, 0, 1.048), (0.42025, 0, 1.093), 0.019),
}
