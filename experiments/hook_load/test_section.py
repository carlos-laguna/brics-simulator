"""Check the home YZ cut without OpenUSD."""

import pytest

from .reference import Vec3
from .section import cut


def test_tapered_solid_is_narrower_at_the_cut_than_in_projection() -> None:
    # Extrude a diamond in Z. No original vertex lies on the section.
    outline = [(0.67, 0), (0.69, -0.02), (0.71, 0), (0.69, 0.02)]
    edges: list[tuple[Vec3, Vec3]] = []
    for z in (0.6, 0.8):
        ring = [(x, y, z) for x, y in outline]
        edges.extend(zip(ring, ring[1:] + ring[:1]))
    edges.extend(((x, y, 0.6), (x, y, 0.8)) for x, y in outline)
    section = cut(edges)
    assert section is not None
    assert (section.front_m, section.rear_m) == pytest.approx((-0.01, 0.01))
    assert (section.bottom_m, section.top_m) == pytest.approx((0.6, 0.8))


@pytest.mark.parametrize("offset_m", [0.0, -1e-8, 1e-8])
def test_shared_cap_edges_at_and_near_the_plane(offset_m: float) -> None:
    # Two diamond caps. Shifting the centre loses |offset| at either tip.
    edges: list[tuple[Vec3, Vec3]] = []
    for y in (-0.256, -0.251):
        ring = [
            (0.7 + dx + offset_m, y, 0.696 + dz)
            for dx, dz in [(0, -0.012), (0.012, 0), (0, 0.012), (-0.012, 0)]
        ]
        edges.extend(zip(ring, ring[1:] + ring[:1]))
    edges.extend((a, b) for (a, _), (b, _) in zip(edges[:4], edges[4:]))
    section = cut(edges + [(b, a) for a, b in edges])
    assert section is not None
    assert (section.front_m, section.rear_m) == (-0.256, -0.251)
    assert (section.bottom_m, section.top_m) == pytest.approx(
        (0.684 + abs(offset_m), 0.708 - abs(offset_m)), abs=1e-12
    )


def test_a_near_miss_is_still_outside_the_plane() -> None:
    assert cut([((0.69, 0, 0), (0.699999, 1, 1))]) is None


@pytest.mark.parametrize("value", [float("inf"), float("nan"), -float("inf")])
def test_non_finite_edge_cannot_be_ignored(value: float) -> None:
    with pytest.raises(ValueError, match="finite"):
        cut([((value, 0, 0), (0.71, 1, 1))])


def test_finite_endpoints_can_overflow_during_interpolation() -> None:
    with pytest.raises(ValueError, match="finite intersection"):
        cut([((0.69, -1e308, 0), (0.71, 1e308, 1))])
