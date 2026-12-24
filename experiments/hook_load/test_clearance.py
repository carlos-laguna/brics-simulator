"""Finite-face controls independent of USD and the example writer."""

from itertools import pairwise

import pytest

from .clearance import approach_gap_m, gap_state
from .fit import Bounds
from .reference import Vec3

FRONT: Bounds = ((0, -0.02, 0), (1, 0, 1))


def wedge(bottom: float, top: float) -> list[tuple[Vec3, Vec3]]:
    """Extrude a sloping YZ profile between X = 0.2 and 0.8 m."""
    rings = []
    for x in (0.2, 0.8):
        rings.append([(x, 0.03, bottom), (x, -0.01, top), (x, 0.05, top)])
    edges = [pair for ring in rings for pair in pairwise(ring + ring[:1])]
    return edges + list(zip(*rings, strict=True))


def test_clipped_edge_limits_clearance_at_the_rim() -> None:
    # Halfway up the edge the gap is +10 mm. Its top projects 10 mm too far.
    assert approach_gap_m("Front", FRONT, wedge(0.8, 1.2)) == pytest.approx(0.01)
    assert approach_gap_m("Front", FRONT, wedge(0.5, 0.9)) == pytest.approx(-0.01)
    assert approach_gap_m("Front", FRONT, wedge(1.1, 1.5)) is None


@pytest.mark.parametrize("offset_um", [-10, 0, 10])
def test_unresolved_rim_engagement_is_unsupported(offset_um: int) -> None:
    with pytest.raises(ValueError, match="vertical coverage"):
        approach_gap_m("Front", FRONT, wedge(1 + offset_um / 1e6, 1.1))


def test_spanning_both_planes_and_partial_width() -> None:
    across = wedge(-0.5, 1.5)
    assert approach_gap_m("Front", FRONT, across) == pytest.approx(0)
    short = (FRONT[0], (0.5, 0, 1))
    with pytest.raises(ValueError, match="partial coverage"):
        approach_gap_m("Front", short, across)


@pytest.mark.parametrize(
    "microns, expected",
    [
        (-10.1, "overlap"),
        (-10, "touch"),
        (-9.9, "touch"),
        (0, "touch"),
        (9.9, "touch"),
        (10, "touch"),
        (10.1, "clear"),
    ],
)
def test_classify_before_rounding(microns: float, expected: str) -> None:
    assert gap_state(microns / 1e6) == expected


def test_a_tip_just_beyond_the_guide_can_reverse_the_sign() -> None:
    # At X = 0.8 the nearest edge gives +3 mm by interpolation (36/40).
    # The tip at X = 0.800004 projects 10 mm across the guide plane.
    rings = [
        [(0.799964, 0.120, z), (0.799964, 0.130, z), (0.800004, -0.010, z)]
        for z in (0.2, 0.6)
    ]
    edges = [pair for ring in rings for pair in pairwise(ring + ring[:1])]
    edges.extend(zip(*rings, strict=True))
    assert approach_gap_m("Front", FRONT, edges) == pytest.approx(-0.010)
    with pytest.raises(ValueError, match="partial coverage"):
        approach_gap_m("Front", (FRONT[0], (0.8, 0, 1)), edges)
