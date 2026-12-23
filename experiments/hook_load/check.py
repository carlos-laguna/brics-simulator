"""Check static geometry and declarations in the exported layer."""

import argparse
import math
from collections import Counter
from itertools import pairwise
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdUtils

from .reference import (
    BLOCK,
    BODIES,
    CYLINDERS,
    EYE,
    HOOK,
    IDENTITY,
    MOUNT,
    SEAT,
    WORLD_BOUNDS,
    Body,
    Quat,
    Vec3,
    check_sling,
    check_values,
)

SUPPORT = "/Lift/Rig/Support"
SLING = "/Lift/Sling"


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def _world(prim: Usd.Prim) -> Gf.Matrix4d:
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def _orientation(name: str, q: Gf.Quatf | Gf.Quatd, expected: Quat = IDENTITY) -> None:
    # q and -q describe the same rotation. All design quaternions have positive w.
    _require(q is not None, name + " missing")
    if q.GetReal() < 0:
        q = -q
    check_values(name, (q.GetReal(), *q.GetImaginary()), expected)


def _transform(
    name: str,
    matrix: Gf.Matrix4d,
    position: Vec3,
    rotation: Quat = IDENTITY,
    scale: Vec3 = (1, 1, 1),
) -> None:
    """Check the basis too, since extracting a rotation can discard scale or shear."""
    check_values(name + " position", tuple(matrix.ExtractTranslation()), position)
    basis = Gf.Matrix4d().SetRotate(Gf.Quatd(*rotation))
    for i in range(3):
        check_values(
            name + " rotation or scale", tuple(matrix[i]), tuple(basis[i] * scale[i])
        )


def _owner(prim: Usd.Prim) -> str:
    """Resolve the nearest active rigid body without inferring articulation membership."""
    while prim and prim.IsActive():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return str(prim.GetPath())
        prim = prim.GetParent()
    raise ValueError("No active rigid body on target or its ancestors")


def _body(stage: Usd.Stage, path: str, expected: Body) -> None:
    prim = stage.GetPrimAtPath(path)
    matrix = _world(prim)
    _transform(path, matrix, expected.position_world_m, expected.rotation_world_wxyz)
    _body_properties(prim, expected)


def _body_properties(prim: Usd.Prim, expected: Body) -> None:
    """Check the body and its attached proxy independently of the parent pose."""
    path = str(prim.GetPath())
    stage = prim.GetStage()
    orient = prim.GetAttribute("xformOp:orient")
    if orient:
        _orientation(path + " rotation", orient.Get(), expected.rotation_world_wxyz)
    rigid = UsdPhysics.RigidBodyAPI(prim)
    _require(rigid.GetRigidBodyEnabledAttr().Get(), path + " disabled")
    _require(rigid.GetKinematicEnabledAttr().Get() is False, path + " kinematic")
    _require(rigid.GetStartsAsleepAttr().Get() is False, path + " asleep")
    check_values(path + " velocity", tuple(rigid.GetVelocityAttr().Get()), (0, 0, 0))
    omega = tuple(map(math.radians, rigid.GetAngularVelocityAttr().Get()))
    check_values(path + " angular velocity", omega, (0, 0, 0))

    mass = UsdPhysics.MassAPI(prim)
    check_values(path + " mass", (mass.GetMassAttr().Get(),), (expected.mass_kg,))
    check_values(
        path + " centre",
        tuple(mass.GetCenterOfMassAttr().Get()),
        expected.centre_body_m,
    )
    check_values(
        path + " inertia",
        tuple(mass.GetDiagonalInertiaAttr().Get()),
        expected.inertia_body_kg_m2,
    )
    _orientation(path + " principal axes", mass.GetPrincipalAxesAttr().Get())

    name = path + "/Proxy"
    proxy = UsdGeom.Cube.Get(stage, name)
    _require(bool(proxy) and _owner(proxy.GetPrim()) == path, name + " owner or type")
    collision = UsdPhysics.CollisionAPI(proxy.GetPrim())
    _require(collision.GetCollisionEnabledAttr().Get(), name + " disabled")
    _require(
        proxy.ComputePurpose() == "proxy" and proxy.ComputeVisibility() == "invisible",
        name + " purpose or visibility",
    )
    _require(not proxy.GetResetXformStack(), name + " detached")
    check_values(name + " size", (proxy.GetSizeAttr().Get(),), (1,))
    _transform(
        name,
        proxy.GetLocalTransformation(),
        expected.centre_body_m,
        scale=expected.size_m,
    )


def _end(
    joint: UsdPhysics.Joint, side: int, owner: str | None, frame: str, local: Vec3
) -> Vec3:
    """Check the target and named datum separately and compose the actual joint pin."""
    prim = joint.GetPrim()
    stage = prim.GetStage()
    name = f"{prim.GetPath()} body{side}"
    rel = prim.GetRelationship(f"physics:body{side}")
    targets = [str(p) for p in rel.GetTargets()]
    expected = [owner] if owner else []
    _require(targets == expected, f"{name} expected {expected}, got {targets}")
    point = prim.GetAttribute(f"physics:localPos{side}").Get()
    _require(point is not None, f"{name} {frame} local position missing")
    check_values(f"{name} {frame} local", tuple(point), local)
    _orientation(
        name + " local rotation", prim.GetAttribute(f"physics:localRot{side}").Get()
    )
    if owner is None:
        return tuple(point)

    body = stage.GetPrimAtPath(targets[0])
    datum = UsdGeom.Xform.Get(stage, owner + "/" + frame)
    label = f"{name} {frame} frame"
    _require(bool(datum) and _owner(datum.GetPrim()) == owner, label + " owner")
    _require(not datum.GetResetXformStack(), label + " detached")
    _transform(label, datum.GetLocalTransformation(), local)
    world = _world(body).Transform(Gf.Vec3d(point))
    frame_world = tuple(_world(datum.GetPrim()).ExtractTranslation())
    landmark = {"Mount": MOUNT, "Seat": SEAT, "Eye": EYE}[frame]
    check_values(label + " world", frame_world, landmark)
    check_values(label + " to joint", frame_world, tuple(world))
    return tuple(world)


def _connections(stage: Usd.Stage) -> None:
    support = UsdPhysics.FixedJoint.Get(stage, SUPPORT)
    sling = UsdPhysics.DistanceJoint.Get(stage, SLING)
    for joint, path, excluded in ((support, SUPPORT, False), (sling, SLING, True)):
        _require(bool(joint), path + " missing or wrong joint type")
        _require(joint.GetJointEnabledAttr().Get(), path + " disabled")
        _require(joint.GetCollisionEnabledAttr().Get() is False, path + " collision")
        _require(
            joint.GetExcludeFromArticulationAttr().Get() == excluded,
            path + " exclusion",
        )
        _require(
            not joint.GetPrim().GetPropertiesInNamespace("drive"), path + " driven"
        )

    _end(support, 0, None, "world", MOUNT)
    mount = _end(support, 1, HOOK, "Mount", (0, 0, 0.18))
    check_values("Mount world", mount, MOUNT)
    seat = _end(sling, 0, HOOK, "Seat", (0.04, 0, -0.20))
    eye = _end(sling, 1, BLOCK, "Eye", (0, -0.06, 0.20))
    minimum = sling.GetMinDistanceAttr().Get()
    maximum = sling.GetMaxDistanceAttr().Get()
    _require(minimum is not None, "Sling minimum missing")
    _require(maximum is not None, "Sling maximum missing")
    check_sling(seat, eye, minimum, maximum)


def _mesh_vertices(prim: Usd.Prim) -> list[Gf.Vec3d]:
    """Require a visible, closed polygon mesh and return its world vertices."""
    path = str(prim.GetPath())
    mesh = UsdGeom.Mesh(prim)
    _require(
        mesh.ComputePurpose() == "default" and mesh.ComputeVisibility() != "invisible",
        path + " hidden",
    )
    _require(mesh.GetOrientationAttr().Get() == "rightHanded", path + " winding")
    _require(mesh.GetSubdivisionSchemeAttr().Get() == "none", path + " subdivision")
    points = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    _require(bool(points and counts and indices), path + " empty mesh")
    valid, reason = UsdGeom.Mesh.ValidateTopology(indices, counts, len(points))
    _require(valid, f"{path} {reason}")
    # In-range indices alone allow an open mesh with unchanged vertex bounds.
    edges: Counter[tuple[int, int]] = Counter()
    offset = 0
    for count in counts:
        face = list(indices[offset : offset + count])
        _require(len(set(face)) == count >= 3, path + " degenerate face")
        edges.update(pairwise(face + face[:1]))
        offset += count
    _require(
        not mesh.GetHoleIndicesAttr().Get()
        and len(set(indices)) == len(points)
        and all(n == edges[b, a] == 1 for (a, b), n in edges.items()),
        path + " expected closed solid",
    )
    matrix = _world(prim)
    vertices = [matrix.Transform(Gf.Vec3d(p)) for p in points]
    _require(
        all(math.isfinite(x) for p in vertices for x in p), path + " non-finite vertex"
    )
    return vertices


def _visual(path: str, vertices: list[Gf.Vec3d]) -> None:
    if path in WORLD_BOUNDS:
        low, high = WORLD_BOUNDS[path]
        check_values(path + " lower bound", tuple(map(min, zip(*vertices))), low)
        check_values(path + " upper bound", tuple(map(max, zip(*vertices))), high)
    else:
        start, end, radius = CYLINDERS[path]
        _require(len(vertices) == 64, path + " expected two 32-point rings")
        for ring, centre in ((vertices[:32], start), (vertices[32:], end)):
            mean = sum(ring, Gf.Vec3d(0)) / len(ring)
            check_values(path + " end centre", tuple(mean), centre)
            for vertex in ring:
                check_values(path + " radius", (math.dist(vertex, mean),), (radius,))


def check(source: Path) -> None:
    """Open a standalone layer and check the default pose and authored declarations.

    Args:
        source: USDA file produced by the companion writer.

    Raises:
        ValueError: The layer disagrees with the static design.
        Tf.ErrorException: OpenUSD could not read the layer.
    """
    _check_suspension(Usd.Stage.Open(str(source)), set())


def _check_suspension(
    stage: Usd.Stage, extra_meshes: set[str]
) -> dict[str, list[Gf.Vec3d]]:
    """Require the exact assembly inventory and return its closed meshes in world SI."""
    layers, files, unresolved = UsdUtils.ComputeAllDependencies(
        stage.GetRootLayer().identifier
    )
    _require(
        len(layers) == 1 and not files and not unresolved, "Expected a standalone layer"
    )
    _require(not stage.GetRootLayer().ListAllTimeSamples(), "Expected a static pose")
    _require(
        stage.GetDefaultPrim() == stage.GetPrimAtPath("/Lift"),
        "Default prim must be /Lift",
    )
    for path in ("/Lift", "/Lift/Rig"):
        parent = UsdGeom.Xform.Get(stage, path)
        _require(bool(parent), f"Expected Xform at {path}")
        _transform(path, _world(parent.GetPrim()), (0, 0, 0))
    _require(UsdGeom.GetStageUpAxis(stage) == "Z", "Expected Z up")
    check_values("metersPerUnit", (UsdGeom.GetStageMetersPerUnit(stage),), (1,))
    check_values(
        "kilogramsPerUnit", (UsdPhysics.GetStageKilogramsPerUnit(stage),), (1,)
    )
    scene = UsdPhysics.Scene.Get(stage, "/Lift/Physics")
    prims = list(stage.Traverse())
    scenes = [str(p.GetPath()) for p in prims if p.IsA(UsdPhysics.Scene)]
    _require(scenes == ["/Lift/Physics"], f"Unexpected physics scenes {scenes}")
    check_values(
        "gravity direction", tuple(scene.GetGravityDirectionAttr().Get()), (0, 0, -1)
    )
    check_values("gravity magnitude", (scene.GetGravityMagnitudeAttr().Get(),), (9.81,))

    for api, label, expected in (
        (UsdPhysics.RigidBodyAPI, "rigid bodies", set(BODIES)),
        (UsdPhysics.MassAPI, "mass properties", set(BODIES)),
        (UsdPhysics.CollisionAPI, "collision proxies", {p + "/Proxy" for p in BODIES}),
        (UsdPhysics.ArticulationRootAPI, "articulation root", {SUPPORT}),
    ):
        actual = {str(p.GetPath()) for p in prims if p.HasAPI(api)}
        _require(actual == expected, f"{label} expected {expected}, got {actual}")
    joints = {str(p.GetPath()) for p in prims if p.IsA(UsdPhysics.Joint)}
    _require(joints == {SUPPORT, SLING}, f"Unexpected joints {joints}")
    for path, body in BODIES.items():
        _body(stage, path, body)
    _connections(stage)
    other = {
        str(p.GetPath())
        for p in prims
        if p.IsA(UsdGeom.Gprim) and not p.IsA(UsdGeom.Mesh)
    }
    _require(other == {p + "/Proxy" for p in BODIES}, f"unexpected geometry {other}")
    meshes = {str(p.GetPath()): p for p in prims if p.IsA(UsdGeom.Mesh)}
    suspension = WORLD_BOUNDS.keys() | CYLINDERS.keys()
    changes = meshes.keys() ^ (suspension | extra_meshes)
    _require(not changes, f"Unexpected or missing meshes {changes}")
    vertices = {path: _mesh_vertices(prim) for path, prim in meshes.items()}
    for path in suspension:
        _visual(path, vertices[path])
    return vertices


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    try:
        check(parser.parse_args().source)
    except ValueError as error:
        parser.exit(1, f"{error}\n")
    print(
        "Static landmarks and USD declarations passed. No import or simulation tested."
    )
    print(
        "Known limitation: OpenUSD 26.5 omitted Hook from the aggregate articulation."
    )
