"""Falsify box-only clearance using the independent block landmarks in metres."""

import pytest

from .fit import RECEIVER, Bounds, block_design, check_fit, gap_m
from .reference import BLOCK, WORLD_BOUNDS

CASTING = WORLD_BOUNDS[BLOCK + "/Visual/Casting"]
RIVET = WORLD_BOUNDS[BLOCK + "/Visual/Rivet0_0"]
FRONT = ((0.060, -0.272, 0.647), (0.800, -0.252, 1.067))


def test_front_guide_clears_casting_but_cuts_through_a_rivet() -> None:
    assert gap_m("Front", FRONT, RIVET) == pytest.approx(0.004)
    shifted = ((0.060, -0.264, 0.647), (0.800, -0.244, 1.067))
    assert gap_m("Front", shifted, CASTING) == pytest.approx(0.004)
    assert gap_m("Front", shifted, RIVET) == pytest.approx(-0.004)


@pytest.mark.parametrize(
    "guide",
    [
        ((0.060, -0.264, 0.720), (0.800, -0.244, 0.740)),
        ((0.060, -0.264, 0.647), (0.180, -0.244, 1.067)),
    ],
)
def test_finite_guide_missing_the_rivet_has_no_gap_to_report(guide: Bounds) -> None:
    assert gap_m("Front", guide, RIVET) is None


def test_partial_cap_projection_needs_more_than_bounds() -> None:
    corner = ((0.688, -0.264, 0.684), (0.689, -0.244, 0.685))
    with pytest.raises(ValueError, match="partial"):
        gap_m("Front", corner, RIVET)


def test_bands_meet_the_seat_before_the_casting() -> None:
    solids = {
        path.split("/")[-1]: bounds
        for path, bounds in WORLD_BOUNDS.items()
        if path.startswith(BLOCK + "/")
    }
    solids["Pin"] = ((0.466, -0.055, 0.976), (0.514, 0.055, 1.024))
    result = check_fit(RECEIVER, solids, CASTING)
    assert (
        "Front: Rivet0_0, Rivet0_1, Rivet1_0, Rivet1_1 +4.000 mm (proxy +12.000 mm)"
        in result
    )
    assert "Seat: Band0, Band1 +0.000 mm" in result
    assert "proxy +3.000 mm" in result
    assert "Rear: Band0, Band1 +9.000 mm" in result
    assert "Left: Casting +10.000 mm" in result
    assert "Right: Casting +10.000 mm" in result
    raised = {**RECEIVER, "Seat": ((0.04, -0.272, 0.630), (0.82, 0.272, 0.650))}
    with pytest.raises(ValueError, match=r"Seat: Band0, Band1 -3.000 mm"):
        check_fit(raised, solids, CASTING)


@pytest.mark.parametrize("clearance_um", [-11, 0, 9, 10, 11])
def test_a_guide_requires_resolved_positive_clearance(clearance_um: int) -> None:
    face = -0.248 - clearance_um / 1e6
    receiver = {**RECEIVER, "Front": (FRONT[0], (0.800, face, 1.067))}
    solids = {
        "Rivet0_0": RIVET,
        "Band0": WORLD_BOUNDS[BLOCK + "/Visual/Band0"],
        "Band1": WORLD_BOUNDS[BLOCK + "/Visual/Band1"],
    }
    if clearance_um > 10:
        check_fit(receiver, solids, CASTING)
    else:
        with pytest.raises(ValueError, match="Front: Rivet0_0"):
            check_fit(receiver, solids, CASTING)


def test_no_translation_can_fit_the_trim_in_a_488_mm_opening() -> None:
    # With fixed yaw and complete guide coverage, Y translation cancels
    # from the sum of the opposing gaps. At least one must be negative.
    front = (FRONT[0], (0.800, -0.244, 1.067))
    rear = ((0.060, 0.244, 0.647), RECEIVER["Rear"][1])
    band = WORLD_BOUNDS[BLOCK + "/Visual/Band0"]
    assert gap_m("Front", front, CASTING) == pytest.approx(0.004)
    assert gap_m("Rear", rear, CASTING) == pytest.approx(0.004)
    a = gap_m("Front", front, RIVET)
    b = gap_m("Rear", rear, band)
    assert a is not None and b is not None
    assert a + b == pytest.approx(-0.003)
    with pytest.raises(ValueError, match=r"Front: Rivet0_0 -4.000 mm \(proxy \+4.000"):
        check_fit(
            {**RECEIVER, "Front": front, "Rear": rear}, {"Rivet0_0": RIVET}, CASTING
        )


@pytest.mark.parametrize(
    "revision, depth, front_mm, rear_mm",
    [(1, 0.480, 4, 9), (2, 0.496, -4, 1)],
)
def test_box_clears_both_depths_but_trim_needs_an_extra_11_mm(
    revision: int, depth: float, front_mm: int, rear_mm: int
) -> None:
    body, solids = block_design(revision)
    assert body.size_m == (depth, 0.72, 0.30)
    assert body.mass_kg == 12
    assert body.inertia_body_kg_m2 == pytest.approx(
        (0.72**2 + 0.30**2, depth**2 + 0.30**2, depth**2 + 0.72**2)
    )
    box = solids["Casting"]
    for face in ("Front", "Rear"):
        assert gap_m(face, RECEIVER[face], box) == pytest.approx((0.504 - depth) / 2)

    front = gap_m("Front", FRONT, solids["Rivet0_0"])
    rear = gap_m("Rear", RECEIVER["Rear"], solids["Band1"])
    assert front is not None and rear is not None
    assert front == pytest.approx(front_mm / 1000)
    assert rear == pytest.approx(rear_mm / 1000)
    # Translating along Y adds to one gap and subtracts from the other.
    assert front + rear == pytest.approx(0.504 - (depth + 0.011))
    if revision == 1:
        check_fit(RECEIVER, solids, box)
    else:
        with pytest.raises(ValueError, match=r"Front: Rivet0_0.*-4.000 mm"):
            check_fit(RECEIVER, solids, box)
