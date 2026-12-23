"""Write a standalone USDA of the inclined sling at its design pose."""

import argparse
import math
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics

type Triple = tuple[float, float, float]

HOOK = "/Lift/Rig/Hook"
BLOCK = "/Lift/Block"
R1_DEPTH_M = 0.480
MOUNT = (0, 0, 0.18)
SEAT = (0.04, 0, -0.20)
EYE = (0, -0.06, 0.20)
ZERO = (0, 0, 0)

STEEL = (0.095, 0.155, 0.215)
PALE = (0.60, 0.72, 0.78)
AMBER = (1, 0.43, 0.035)
DARK = (0.018, 0.047, 0.08)


def _loft(
    stage: Usd.Stage, path: str, rings: list[list[Triple]], colour: Triple
) -> None:
    """Cap the first and last sections and join corresponding edges with quads."""
    points = [Gf.Vec3f(*point) for ring in rings for point in ring]
    n = len(rings[0])
    faces = [list(reversed(range(n))), list(range(len(points) - n, len(points)))]
    for start in range(0, len(points) - n, n):
        for i in range(n):
            left, right = start + i, start + (i + 1) % n
            faces.append([left, right, right + n, left + n])
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreatePointsAttr(points)
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(points))
    mesh.CreateFaceVertexCountsAttr([len(face) for face in faces])
    mesh.CreateFaceVertexIndicesAttr([index for face in faces for index in face])
    mesh.CreateDisplayColorAttr([Gf.Vec3f(*colour)])


def _shaft(
    stage: Usd.Stage,
    path: str,
    start: Triple,
    end: Triple,
    radius: float,
    colour: Triple,
) -> None:
    """Extrude a regular 32-gon between the given pin or shaft centres."""
    axis = (Gf.Vec3d(*end) - Gf.Vec3d(*start)).GetNormalized()
    u = Gf.Cross(axis, Gf.Vec3d(1, 1, 1)).GetNormalized()
    v = Gf.Cross(axis, u)
    offsets = [
        radius * (math.cos(angle) * u + math.sin(angle) * v)
        for angle in (math.tau * i / 32 for i in range(32))
    ]
    rings = [[tuple(Gf.Vec3d(*p) + offset) for offset in offsets] for p in (start, end)]
    _loft(stage, path, rings, colour)


def _box(
    stage: Usd.Stage,
    path: str,
    centre: Triple,
    size: Triple,
    colour: Triple,
    bevel: float = 0,
) -> None:
    """Clip each plan corner by the same distance before extruding in Z."""
    x, y, z = centre
    a, b, h = (length / 2 for length in size)
    outline = [(-a, -b), (a, -b), (a, b), (-a, b)]
    if bevel:
        outline = [
            (-a + bevel, -b),
            (a - bevel, -b),
            (a, -b + bevel),
            (a, b - bevel),
            (a - bevel, b),
            (-a + bevel, b),
            (-a, b - bevel),
            (-a, -b + bevel),
        ]
    rings = [[(x + dx, y + dy, t) for dx, dy in outline] for t in (z - h, z + h)]
    _loft(stage, path, rings, colour)


def _frame(stage: Usd.Stage, path: str, offset: Triple) -> UsdGeom.Xform:
    node = UsdGeom.Xform.Define(stage, path)
    node.AddTranslateOp().Set(Gf.Vec3d(*offset))
    return node


def _body(node: UsdGeom.Xform, kg: float, size: Triple, centre: Triple) -> None:
    """Use the same local box for the inertia and the hidden collision proxy."""
    prim = node.GetPrim()
    rigid = UsdPhysics.RigidBodyAPI.Apply(prim)
    rigid.CreateRigidBodyEnabledAttr(True)
    rigid.CreateKinematicEnabledAttr(False)
    rigid.CreateStartsAsleepAttr(False)
    rigid.CreateVelocityAttr(Gf.Vec3f(0))
    rigid.CreateAngularVelocityAttr(Gf.Vec3f(0))
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(kg)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(*centre))
    mass.CreatePrincipalAxesAttr(Gf.Quatf(1))
    moments = [
        kg * sum(d * d for j, d in enumerate(size) if j != i) / 12 for i in range(3)
    ]
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*moments))
    proxy = UsdGeom.Cube.Define(prim.GetStage(), prim.GetPath().AppendChild("Proxy"))
    proxy.CreateSizeAttr(1)
    proxy.AddTranslateOp().Set(Gf.Vec3d(*centre))
    proxy.AddScaleOp().Set(Gf.Vec3f(*size))
    proxy.CreatePurposeAttr("proxy")
    proxy.CreateVisibilityAttr("invisible")
    UsdPhysics.CollisionAPI.Apply(proxy.GetPrim()).CreateCollisionEnabledAttr(True)


def _hook(stage: Usd.Stage) -> None:
    node = _frame(stage, HOOK, (0, 0, 1.80))
    _body(node, 2, (0.36, 0.12, 0.42), (0.04, 0, -0.03))
    _frame(stage, HOOK + "/Mount", MOUNT)
    _frame(stage, HOOK + "/Seat", SEAT)
    UsdGeom.Scope.Define(stage, HOOK + "/Visual")
    path = HOOK + "/Visual/"
    _shaft(stage, path + "Shank", (0, 0, 0.062), (0, 0, 0.17), 0.039, STEEL)
    _shaft(stage, path + "Collar", (0, 0, 0.105), (0, 0, 0.152), 0.060, AMBER)
    _shaft(stage, path + "Cap", (0, 0, 0.158), MOUNT, 0.054, DARK)

    # Outer and inner XZ stations from the shank around the bow to the tip.
    sections = [
        (-0.04, 0.105, 0.04, 0.105),
        (-0.047, 0.068, 0.04, 0.066),
        (-0.098, 0.039, -0.012, -0.008),
        (-0.128, -0.002, -0.046, -0.027),
    ]
    for i in range(25):
        angle = math.pi + i * math.pi / 24
        c, s = math.cos(angle), math.sin(angle)
        sections.append(
            (0.04 + 0.18 * c, -0.06 + 0.18 * s, 0.04 + 0.10 * c, -0.06 + 0.10 * s)
        )
    sections.extend([(0.208, -0.018, 0.149, -0.022), (0.176, 0.036, 0.163, 0.030)])
    rings = [
        [(x, -0.033, z), (x, 0.033, z), (u, 0.033, w), (u, -0.033, w)]
        for x, z, u, w in sections
    ]
    _loft(stage, path + "Bow", rings, AMBER)
    x, _, z = SEAT
    _shaft(stage, path + "Pin", (x, -0.055, z), (x, 0.055, z), 0.024, DARK)
    _shaft(stage, path + "PinCap", (x, -0.059, z), (x, -0.055, z), 0.013, PALE)


def _block(stage: Usd.Stage, depth_m: float = R1_DEPTH_M) -> None:
    """Build outwards from the casting faces, keeping the lifting point fixed."""
    node = _frame(stage, BLOCK, (0.43, 0, 0.80))
    half_angle_cos = math.sqrt(0.5)
    node.AddOrientOp().Set(Gf.Quatf(half_angle_cos, 0, 0, half_angle_cos))
    size = (depth_m, 0.72, 0.30)
    _body(node, 12, size, ZERO)
    _frame(stage, BLOCK + "/Eye", EYE)
    UsdGeom.Scope.Define(stage, BLOCK + "/Visual")
    path = BLOCK + "/Visual/"
    _box(stage, path + "Casting", ZERO, size, (0.025, 0.335, 0.395), 0.020)
    front = -depth_m / 2
    band_front = front - 0.003
    for i, y in enumerate((-0.27, 0.27)):
        _box(
            stage,
            path + f"Band{i}",
            (0, y, 0),
            (-2 * band_front, 0.052, 0.306),
            STEEL,
            0.005,
        )
        for j, z in enumerate((-0.104, 0.104)):
            _shaft(
                stage,
                path + f"Rivet{i}_{j}",
                (band_front - 0.005, y, z),
                (band_front, y, z),
                0.012,
                PALE,
            )
    plate_thickness = 0.004
    _box(
        stage,
        path + "Plate",
        (front - plate_thickness / 2, 0, 0),
        (plate_thickness, 0.288, 0.090),
        DARK,
    )
    mark_x = front - plate_thickness - 0.001
    for i, y in enumerate((0.074, 0, -0.074)):
        _box(stage, path + f"Mark{i}", (mark_x, y, 0), (0.002, 0.042, 0.044), AMBER)
    _, y, z = EYE
    _box(stage, path + "Foot", (0, y, 0.157), (0.16, 0.19, 0.014), STEEL, 0.015)
    _box(stage, path + "Lug", (0, y, 0.197), (0.060, 0.108, 0.080), AMBER, 0.009)
    _shaft(stage, path + "Pin", (-0.055, y, z), (0.055, y, z), 0.024, DARK)
    _shaft(stage, path + "PinCap", (-0.059, y, z), (-0.055, y, z), 0.013, PALE)


def _joint(
    joint: UsdPhysics.Joint,
    parent: str | None,
    child: str,
    a: Triple,
    b: Triple,
    *,
    excluded: bool,
) -> None:
    """Leave the first relationship absent only for the world support."""
    if parent:
        joint.CreateBody0Rel().SetTargets([parent])
    joint.CreateBody1Rel().SetTargets([child])
    joint.CreateLocalPos0Attr(Gf.Vec3f(*a))
    joint.CreateLocalPos1Attr(Gf.Vec3f(*b))
    joint.CreateLocalRot0Attr(Gf.Quatf(1))
    joint.CreateLocalRot1Attr(Gf.Quatf(1))
    joint.CreateJointEnabledAttr(True)
    joint.CreateExcludeFromArticulationAttr(excluded)
    joint.CreateCollisionEnabledAttr(False)


def _suspension() -> Usd.Stage:
    """Place the suspension once, including the world side of the fixed joint."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Lift").GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/Lift/Physics")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    UsdGeom.Xform.Define(stage, "/Lift/Rig")
    _hook(stage)
    _block(stage)
    support = UsdPhysics.FixedJoint.Define(stage, "/Lift/Rig/Support")
    UsdPhysics.ArticulationRootAPI.Apply(support.GetPrim())
    _joint(support, None, HOOK, (0, 0, 1.98), MOUNT, excluded=False)
    sling = UsdPhysics.DistanceJoint.Define(stage, "/Lift/Sling")
    _joint(sling, HOOK, BLOCK, SEAT, EYE, excluded=True)
    sling.CreateMinDistanceAttr(-1)
    sling.CreateMaxDistanceAttr(0.75)

    # Draw the static centreline and two sleeves from the placed pin frames.
    UsdGeom.Scope.Define(stage, "/Lift/Visual")
    a, b = (
        UsdGeom.Xform.Get(stage, path)
        .ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        .ExtractTranslation()
        for path in (HOOK + "/Seat", BLOCK + "/Eye")
    )
    _shaft(stage, "/Lift/Visual/Line", tuple(a), tuple(b), 0.012, (0.93, 0.115, 0.035))
    for name, p, q in (("Upper", a, b), ("Lower", b, a)):
        start = p + 0.080 * (q - p)
        end = p + 0.155 * (q - p)
        _shaft(stage, "/Lift/Visual/" + name, tuple(start), tuple(end), 0.019, STEEL)
    return stage


def build(target: Path) -> None:
    """Write a new, self-contained layer in metres, kilograms and seconds.

    Args:
        target: New .usda path in an existing directory.

    Raises:
        ValueError: The extension is not .usda.
        OSError: The path already exists or cannot be written.
    """
    if target.suffix != ".usda":
        raise ValueError("Choose a new .usda file")
    stage = _suspension()
    layer = stage.GetRootLayer().ExportToString()
    with target.open("x", encoding="utf-8") as stream:
        stream.write(layer)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", type=Path)
    try:
        build(parser.parse_args().target)
    except (ValueError, OSError) as error:
        parser.exit(1, f"{error}\n")
