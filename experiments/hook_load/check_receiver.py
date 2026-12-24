"""Check a saved receiver sample and report signed gaps in the home axes."""

import argparse
import math
from dataclasses import dataclass, replace
from itertools import pairwise, product
from pathlib import Path
from typing import Literal

from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdUtils

from .check import _body_properties, _mesh_vertices, _require, _transform, _world
from .clearance import Edges
from .fit import RECEIVER, Bounds, block_design, check_fit
from .reference import (
    BLOCK,
    EYE,
    IDENTITY,
    TOLERANCE,
    Vec3,
    check_values,
)

_BAY = "/Lift/Receiver"
_PROXY = BLOCK + "/Proxy"

# Home Y and Z displacements (m) and extra block yaw about +Z (rad).
_APPROACH = {
    "aligned-500": (0, 0.500, 0),
    "aligned-400": (0, 0.400, 0),
    "aligned-320": (0, 0.320, 0),
    "offset-500": (-0.008, 0.500, 0),
    "offset-400": (-0.008, 0.400, 0),
    "offset-320": (-0.008, 0.320, 0),
    "yaw-positive-320": (0, 0.320, 0.020),
    "yaw-negative-320": (0, 0.320, -0.020),
}


@dataclass(frozen=True)
class Sample:
    """Block revision, source pose and copied edges in home metres by part.

    The fit report is empty unless the caller also required clearance.
    """

    revision: int
    pose: str
    edges_m: dict[str, Edges]
    fit_report: str


def _bounds(points: list[Gf.Vec3d]) -> Bounds:
    return tuple(map(min, zip(*points))), tuple(map(max, zip(*points)))


def _reference_points(name: str, bounds: Bounds) -> list[Vec3]:
    """Recover the design vertices directly from the home elevations."""
    (x0, y0, z0), (x1, y1, z1) = bounds
    if name.startswith(("Rivet", "Pin")):
        # The 32-sided end caps lie in XZ, including the four cardinal points.
        radius = (x1 - x0) / 2
        return [
            (
                (x0 + x1) / 2 + radius * math.cos(i * math.pi / 16),
                y,
                (z0 + z1) / 2 + radius * math.sin(i * math.pi / 16),
            )
            for y in (y0, y1)
            for i in range(32)
        ]
    bevel = {
        "Casting": 0.020,
        "Band0": 0.005,
        "Band1": 0.005,
        "Foot": 0.015,
        "Lug": 0.009,
    }.get(name, 0)
    corners = list(product((x0, x1), (y0, y1), (z0, z1)))
    if not bevel:
        return corners
    # Each clipped corner contributes one vertex along each incident plan edge.
    return [(x + (bevel if x == x0 else -bevel), y, z) for x, y, z in corners] + [
        (x, y + (bevel if y == y0 else -bevel), z) for x, y, z in corners
    ]


def _turn(point: Vec3, yaw_rad: float) -> Vec3:
    """Rotate a home point about the vertical through the casting centre."""
    x, y, z = point
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    u = x - 0.430
    return 0.430 + u * c - y * s, u * s + y * c, z


def _check_vertices(
    name: str, points: list[Gf.Vec3d], bounds: Bounds, yaw_rad: float = 0
) -> None:
    expected = _reference_points(name, bounds)
    if yaw_rad:
        # Rotate the design vertices, including bevels and cap polygons.
        # The component tolerance applies in home axes after the turn.
        expected = [_turn(p, yaw_rad) for p in expected]
    _require(len(points) == len(expected), f"{name} vertex count")
    for point in points:
        match = min(expected, key=lambda p: math.dist(point, p))
        check_values(name + " vertex", tuple(point), match)
        expected.remove(match)


def _check_solid(
    mesh: UsdGeom.Mesh, points: list[Gf.Vec3d], bounds: Bounds | None
) -> Edges:
    """Check convexity and edges, plus the vertex profile for aligned solids."""
    edges: Edges = []
    name = mesh.GetPrim().GetName()
    if bounds is not None:
        _check_vertices(name, points, bounds)
    indices = iter(mesh.GetFaceVertexIndicesAttr().Get())
    for count in mesh.GetFaceVertexCountsAttr().Get():
        face = [points[next(indices)] for _ in range(count)]
        edges.extend((tuple(p), tuple(q)) for p, q in pairwise(face + face[:1]))
        a, b, c = face[:3]
        normal = Gf.Cross(b - a, c - a).GetNormalized()
        _require(
            normal.GetLength() > 0.99
            and all(abs(Gf.Dot(normal, p - a)) <= TOLERANCE for p in face)
            and all(Gf.Dot(normal, p - a) <= TOLERANCE for p in points),
            f"{name} facing or planarity",
        )
        # Paired edges alone permit crossed loops in place of box walls.
        # Each directed side must bound the entire convex face on its left.
        _require(
            all(
                Gf.Dot(Gf.Cross(q - p, r - p), normal) > 0
                for p, q in pairwise(face + face[:1])
                for r in face
                if r != p and r != q
            ),
            f"{name} expected convex face",
        )
    return edges


def _frames(stage: Usd.Stage, *, approach: bool) -> Gf.Matrix4d:
    """Verify the shared pose and part identities. Return home to world."""
    root = stage.GetDefaultPrim()
    _require(bool(root) and str(root.GetPath()) == "/Lift", "Expected /Lift")
    pose = root.GetCustomDataByKey("pose")
    if approach:
        _require(isinstance(pose, str) and pose in _APPROACH, "Expected approach pose")
    else:
        _require(pose in ("home", "moved"), "Expected home or moved pose")
    moved = pose == "moved"
    rotation = (
        (math.cos(math.pi / 12), 0, 0, math.sin(math.pi / 12)) if moved else IDENTITY
    )
    transform = _world(root)
    _transform("Lift", transform, (0.30, -0.20, 0.10) if moved else (0, 0, 0), rotation)
    for path, part, instance in (
        (BLOCK, "block.lug", "block.01"),
        (_BAY, "receiver.box", "bay.01"),
    ):
        prim = stage.GetPrimAtPath(path)
        _require(
            prim.IsA(UsdGeom.Xform) and not UsdGeom.Xform(prim).GetResetXformStack(),
            path + " detached",
        )
        for key, value in (("partId", part), ("instanceId", instance)):
            _require(prim.GetCustomDataByKey(key) == value, f"{path} {key}")
    revision = stage.GetPrimAtPath(_BAY).GetCustomDataByKey("revision")
    _require(type(revision) is int and revision == 1, _BAY + " revision")
    _transform(
        "Receiver",
        UsdGeom.Xform.Get(stage, _BAY).GetLocalTransformation(),
        (0.43, 0, 0.647),
    )
    eye = UsdGeom.Xform.Get(stage, BLOCK + "/Eye")
    _require(bool(eye) and not eye.GetResetXformStack(), "Eye missing or detached")
    _transform("Eye", eye.GetLocalTransformation(), (0, -0.06, 0.20))
    return transform


def read_sample(stage: Usd.Stage, *, require_fit: bool = False) -> Sample:
    """Read the complete receiver design, including solids outside the cut.

    Args:
        stage: Open standalone layer written by the receiver example.
        require_fit: Also check seating and guide clearance, preserving the
            original diagnostic order for each revision.

    Raises:
        ValueError: Invalid design or a required fit check failed.
    """
    return _read_sample(stage, mode="fit" if require_fit else "design")


def _read_sample(
    stage: Usd.Stage, *, mode: Literal["design", "fit", "approach"]
) -> Sample:
    """Verify the saved assembly before either of the two clearance checks."""
    approach = mode == "approach"
    require_fit = mode == "fit"
    root = stage.GetRootLayer()
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(root.identifier)
    _require(
        len(layers) == 1
        and not assets
        and not unresolved
        and not root.ListAllTimeSamples(),
        "Expected one static layer",
    )
    _require(UsdGeom.GetStageMetersPerUnit(stage) == 1, "Expected metersPerUnit 1")
    _require(
        UsdPhysics.GetStageKilogramsPerUnit(stage) == 1, "Expected kilogramsPerUnit 1"
    )
    _require(UsdGeom.GetStageUpAxis(stage) == "Z", "Expected Z up")
    prims = list(stage.Traverse())
    for api, label, expected in (
        (UsdPhysics.RigidBodyAPI, "rigid bodies", {BLOCK}),
        (UsdPhysics.MassAPI, "mass properties", {BLOCK}),
        (UsdPhysics.CollisionAPI, "collision proxies", {_PROXY}),
    ):
        _require(
            {str(p.GetPath()) for p in prims if p.HasAPI(api)} == expected,
            f"Unexpected {label}",
        )
    block = stage.GetPrimAtPath(BLOCK)
    revision = block.GetCustomDataByKey("revision")
    body, design = block_design(revision)
    transform = _frames(stage, approach=approach)
    pose = stage.GetDefaultPrim().GetCustomDataByKey("pose")
    dy, dz, yaw_rad = 0.0, 0.0, 0.0
    if approach:
        _require(revision == 1, "Expected block.lug revision 1")
        dy, dz, yaw_rad = _APPROACH[pose]
    if yaw_rad:
        half = math.pi / 4 + yaw_rad / 2
        body = replace(body, rotation_world_wxyz=(math.cos(half), 0, 0, math.sin(half)))

    def placed(point: Vec3) -> Vec3:
        x, y, z = point
        return x, y + dy, z + dz

    design = {name: (placed(lo), placed(hi)) for name, (lo, hi) in design.items()}
    _body_properties(block, body)
    meshes = {
        **{f"{BLOCK}/Visual/{name}": bounds for name, bounds in design.items()},
        **{f"{_BAY}/{name}": bounds for name, bounds in RECEIVER.items()},
    }
    shapes = {str(p.GetPath()) for p in prims if p.IsA(UsdGeom.Gprim)}
    _require(shapes == set(meshes) | {_PROXY}, "Unexpected or missing geometry")
    inverse = transform.GetInverse()
    measured = {}
    vertices = {}
    edges = {}
    for path in meshes:
        mesh = UsdGeom.Mesh.Get(stage, path)
        _require(
            bool(mesh) and not mesh.GetResetXformStack(), path + " missing or detached"
        )
        points = [inverse.Transform(p) for p in _mesh_vertices(mesh.GetPrim())]
        vertices[path] = points
        measured[path] = _bounds(points)
        # Only aligned shapes can be reconstructed from measured bounds.
        # Every mesh is also checked against its placed design below.
        name = mesh.GetPrim().GetName()
        aligned = not yaw_rad or name in RECEIVER
        edges[name] = _check_solid(mesh, points, measured[path] if aligned else None)
    cube = UsdGeom.Cube.Get(stage, _PROXY)
    matrix = _world(cube.GetPrim()) * inverse
    half = cube.GetSizeAttr().Get() / 2
    corners = [matrix.Transform(Gf.Vec3d(*p)) for p in product((-half, half), repeat=3)]
    proxy = _bounds(corners)

    receiver = {name: measured[f"{_BAY}/{name}"] for name in RECEIVER}
    solids = {name: measured[f"{BLOCK}/Visual/{name}"] for name in design}
    # The r1 fault examples deliberately move a part. Report the measured
    # clash first there. The r2 clash must never mask a stale design feature.
    report = ""
    if require_fit and revision == 1:
        report = check_fit(receiver, solids, proxy)
    _transform(
        "Block",
        UsdGeom.Xform.Get(stage, BLOCK).GetLocalTransformation(),
        placed(body.position_world_m),
        body.rotation_world_wxyz,
    )
    eye = _world(stage.GetPrimAtPath(BLOCK + "/Eye")).ExtractTranslation()
    expected_eye = placed(EYE)
    if yaw_rad:
        expected_eye = _turn(expected_eye, yaw_rad)
    if pose == "moved":
        expected_eye = (0.30 + 0.49 * math.sqrt(3) / 2, 0.045, 1.10)
    check_values("Eye world", tuple(eye), expected_eye)
    _check_vertices("Proxy", corners, design["Casting"], yaw_rad)
    for path, bounds in meshes.items():
        # Measured extrema alone can hide a bevel error plus a mesh offset.
        name = path.split("/")[-1]
        _check_vertices(
            name, vertices[path], bounds, 0 if name in RECEIVER else yaw_rad
        )
    if require_fit and revision == 2:
        report = check_fit(receiver, solids, proxy, report_all=True)

    # The cube has no authored faces. In product order changing one sign
    # changes just one bit of the corner index, even after transformation.
    edges["Proxy"] = [
        (tuple(point), tuple(corners[i + bit]))
        for i, point in enumerate(corners)
        for bit in (1, 2, 4)
        if not i & bit
    ]
    return Sample(revision, pose, edges, report)


def check(source: Path) -> str:
    """Read the default pose from a standalone USDA and report signed gaps.

    Args:
        source: Layer written by the receiver example.

    Raises:
        ValueError: Invalid design or failed fit.
        Tf.ErrorException: OpenUSD could not open the layer.
    """
    stage = Usd.Stage.Open(str(source))
    return read_sample(stage, require_fit=True).fit_report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    try:
        print(check(parser.parse_args().source))
    except ValueError as error:
        parser.exit(1, f"{error}\n")
