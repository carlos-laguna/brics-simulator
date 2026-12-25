"""Measure the casting underside over the finite right guide."""

from dataclasses import dataclass
from typing import Any

from experiments.hook_load.fit import Bounds, block_design, reference_points

from .motion import Vec3
from .receiver import _inspect, _receiver


@dataclass(frozen=True)
class Clearance:
    """Sampled casting geometry in world metres relative to the guide top.

    Overlap is the signed X intersection width (negative when separated).
    Bottom is the lowest vertex height relative to the top anywhere on the
    casting. Gap uses only the part over the guide, or None outside it.
    """

    overlap_m: float
    bottom_m: float
    gap_m: float | None


def clearance(
    position_m: Vec3, rotation_wxyz: tuple[float, float, float, float]
) -> Clearance:
    """Check a single approach pose against the compiled CPU surfaces.

    Args:
        position_m: Casting centre in world XYZ, in metres.
        rotation_wxyz: Unit quaternion from body to world axes.

    Returns:
        A fresh measurement of the underside at the right guide.

    Raises:
        ValueError: Invalid pose, competing surfaces or ambiguous coverage.
        RuntimeError: Missing optional engine.
    """
    _, solver = _receiver(0.020)
    m = solver.mj_model
    ids, local = _inspect(m, 0.020)
    p, rotations = _poses([position_m], [rotation_wxyz])
    return _clearances(local, p, rotations, _right(m, ids))[0]


def _right(m: Any, ids: dict[str, int]) -> Bounds:
    g = ids["Right"]
    return tuple(m.geom_pos[g] - m.geom_size[g]), tuple(m.geom_pos[g] + m.geom_size[g])


def _poses(
    positions: list[Vec3], quaternions: list[tuple[float, float, float, float]]
) -> tuple[Any, Any]:
    import mujoco
    import numpy as np

    p = np.array(positions)
    if p.shape != (len(positions), 3) or not np.isfinite(p).all():
        raise ValueError("Invalid position")
    rotations = np.empty((len(p), 3, 3))
    for q, r in zip(quaternions, rotations, strict=True):
        length = np.linalg.norm(q)
        if len(q) != 4 or not abs(length - 1) < 1e-6:
            raise ValueError("Invalid orientation")
        mujoco.mju_quat2Mat(r.ravel(), np.array(q) / length)
    return p, rotations


def _clearances(
    local: dict[str, Any], p: Any, rotations: Any, wall: Bounds
) -> tuple[Clearance, ...]:
    import numpy as np

    (left, _, _), (right, _, top) = wall
    _, design = block_design(1)
    for name, box in design.items():
        vertices = local.get(name)
        if vertices is None:
            home = np.array(reference_points(name, box)) - [0.43, 0, 0.8]
            vertices = home[:, [1, 0, 2]] * [1, -1, 1]
        world = rotations @ vertices.T + p[:, :, None]
        low = world[:, 2].min(axis=1)
        if low.min() <= 0.14701:
            raise ValueError(f"Unexpected seat approach by {name}")
        # Require full Y coverage for the casting before clipping only in X.
        # All other features must be above the guides or inside the opening.
        entering = world[low <= 0.56701]
        if (
            np.any(entering[:, 0] <= 0.06001)
            or np.any(abs(entering[:, 1]) >= 0.25199)
            or (name != "Casting" and np.any(entering[:, 0] >= 0.79999))
        ):
            raise ValueError(f"Insufficient guide clearance for {name}")

    world = rotations @ local["Casting"].T + p[:, :, None]
    if np.any(abs(world[:, 1]) >= 0.25199):
        raise ValueError("Ambiguous transverse coverage of Casting")
    x = world[:, 0]
    z = world[:, 2] - top
    width = np.minimum(right, x.max(axis=1)) - np.maximum(left, x.min(axis=1))
    bottom = z.min(axis=1)
    if np.any((abs(width) <= 1e-5) & (bottom <= 1e-5)):
        raise ValueError("Near-edge overlap is ambiguous")
    gap = np.where((x >= left) & (x <= right), z, np.inf).min(axis=1)
    # A convex hull clipped by parallel planes has only original vertices
    # and edge crossings. All 120 vertex pairs include every edge. The
    # extra chords stay inside the casting and cannot lower this minimum.
    a, b = np.triu_indices(x.shape[1], 1)
    for plane in (left, right):
        dx = x[:, b] - x[:, a]
        rows, pairs = np.nonzero((x[:, a] - plane) * (x[:, b] - plane) < 0)
        i, j = a[pairs], b[pairs]
        fraction = (plane - x[rows, i]) / dx[rows, pairs]
        height = z[rows, i] + fraction * (z[rows, j] - z[rows, i])
        np.minimum.at(gap, rows, height)
    return tuple(
        Clearance(float(w), float(b), float(g) if w >= 0 else None)
        for w, b, g in zip(width, bottom, gap, strict=True)
    )
