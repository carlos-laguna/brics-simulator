"""Reopen the separate fit sample with the optional OpenUSD bindings."""

import os
from importlib.util import find_spec
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("BRICS_RUN_USD_TESTS") != "1" and find_spec("pxr") is None,
    reason="Install usd-core to check the static receiver",
)


def test_export_reuses_the_block_without_the_suspension(tmp_path: Path) -> None:
    from pxr import Usd, UsdGeom

    from .receiver import build

    target = tmp_path / "fit.usda"
    build(target)
    stage = Usd.Stage.Open(str(target))
    assert {p.GetName() for p in stage.GetDefaultPrim().GetChildren()} == {
        "Block",
        "Receiver",
    }
    assert sum(p.IsA(UsdGeom.Mesh) for p in stage.Traverse()) == 20
    with pytest.raises(FileExistsError):
        build(target, obstructed=True)
    with pytest.raises(ValueError, match="usda"):
        build(tmp_path / "fit.usdc")


@pytest.mark.parametrize("moved", [False, True], ids=["home", "common-yaw"])
def test_rivets_limit_clearance_in_both_frames(tmp_path: Path, moved: bool) -> None:
    from pxr import Gf, Usd, UsdGeom

    from .check_receiver import check
    from .receiver import build

    good = tmp_path / "clear.usda"
    build(good, moved=moved)
    stage = Usd.Stage.Open(str(good))
    cache = UsdGeom.XformCache()
    eye = stage.GetPrimAtPath("/Lift/Block/Eye")
    point = cache.GetLocalToWorldTransform(eye).ExtractTranslation()
    expected = (0.724352448, 0.045, 1.10) if moved else (0.49, 0, 1.00)
    assert tuple(point) == pytest.approx(expected, abs=5e-6)
    if not moved:
        # Front cap of the lower right rivet at the original quarter turn.
        cap = UsdGeom.Mesh.Get(stage, "/Lift/Block/Visual/Rivet0_0")
        matrix = cache.GetLocalToWorldTransform(cap.GetPrim())
        ring = [matrix.Transform(Gf.Vec3d(p)) for p in cap.GetPointsAttr().Get()[:32]]
        centre = sum(ring, Gf.Vec3d(0)) / 32
        assert tuple(centre) == pytest.approx((0.700, -0.248, 0.696), abs=5e-6)
    result = check(good)
    assert (
        "Front: Rivet0_0, Rivet0_1, Rivet1_0, Rivet1_1 +4.000 mm (proxy +12.000 mm)"
        in result
    )
    assert "Seat: Band0, Band1 +0.000 mm (proxy +3.000 mm)" in result
    bad = tmp_path / "clash.usda"
    build(bad, moved=moved, obstructed=True)
    with pytest.raises(
        ValueError, match=r"Front: Rivet0_0.* -4.000 mm \(proxy \+4.000 mm\)"
    ):
        check(bad)


@pytest.mark.parametrize(
    "fault, message",
    [
        ("units", "metersPerUnit"),
        ("mass-unit", "kilogramsPerUnit"),
        ("combined", "Eye world"),
        ("dent", "Front.*vertex"),
        ("axis", "Z up"),
        ("revision", "Receiver.*revision"),
        ("pose", "Lift.*rotation"),
        ("anchor", "Eye.*position"),
        ("detached", "Proxy detached"),
        ("owner", "rigid bodies"),
        ("stale", "Proxy.*scale"),
        ("double", "Receiver.*position"),
        ("shift", r"Front: Rivet0_0.* -4.000 mm \(proxy \+4.000"),
        ("tight", r"Front: Rivet0_0.*0.000 mm"),
        ("raised", "Seat: Band0, Band1 -3.000 mm"),
        ("miss", "Front.*misses"),
        ("extra", "geometry"),
        ("corner", "Front.*vertex"),
        ("rivet", "Rivet0_0.*vertex"),
        ("pin", "Pin.*vertex"),
        ("inverted", "Seat.*facing"),
        ("open", "Band0.*closed"),
        ("guide", "Rear.*vertex"),
    ],
)
def test_check_rejects_edited_samples(tmp_path: Path, fault: str, message: str) -> None:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from .check_receiver import check
    from .receiver import build

    source = tmp_path / "moved.usda"
    build(source, moved=True)
    check(source)
    stage = Usd.Stage.Open(str(source))
    block = stage.GetPrimAtPath("/Lift/Block")
    proxy = block.GetChild("Proxy")
    bay = stage.GetPrimAtPath("/Lift/Receiver")
    front = UsdGeom.Mesh(bay.GetChild("Front"))
    seat = UsdGeom.Mesh(bay.GetChild("Seat"))
    match fault:
        case "units":
            UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        case "mass-unit":
            UsdPhysics.SetStageKilogramsPerUnit(stage, 1000)
        case "combined":
            # Two individually acceptable Z offsets move the world anchor 8 µm.
            stage.GetDefaultPrim().GetAttribute("xformOp:translate").Set(
                (0.30, -0.20, 0.100004)
            )
            block.GetChild("Eye").GetAttribute("xformOp:translate").Set(
                (0, -0.06, 0.200004)
            )
        case "dent":
            # A single corner moving inwards near the seat cannot hit a rivet.
            points = front.GetPointsAttr().Get()
            points[2] += Gf.Vec3f(0, 0.008, 0)
            front.GetPointsAttr().Set(points)
        case "axis":
            UsdGeom.SetStageUpAxis(stage, "Y")
        case "revision":
            bay.SetCustomDataByKey("revision", 2)
        case "pose":
            stage.GetDefaultPrim().GetAttribute("xformOp:rotateZ").Set(-30)
        case "anchor":
            block.GetChild("Eye").GetAttribute("xformOp:translate").Set(
                (0.001, -0.06, 0.20)
            )
        case "detached":
            UsdGeom.Cube(proxy).SetResetXformStack(True)
        case "owner":
            UsdPhysics.RigidBodyAPI.Apply(proxy)
        case "stale":
            proxy.GetAttribute("xformOp:scale").Set((0.48, 0.70, 0.30))
        case "double":
            bay.GetAttribute("xformOp:translate").Set((0.86, 0, 1.294))
        case "shift":
            block.GetAttribute("xformOp:translate").Set((0.43, -0.008, 0.80))
        case "tight":
            front.AddTranslateOp().Set((0, 0.004, 0))
        case "raised":
            seat.AddTranslateOp().Set((0, 0, 0.003))
        case "miss":
            front.AddTranslateOp().Set((0, 0.008, 0.50))
        case "extra":
            UsdGeom.Cube.Define(stage, "/Lift/Obstacle")
        case "corner" | "rivet" | "pin":
            # An inward edit can keep the entire bounding box intact.
            name = {"corner": "Front", "rivet": "Rivet0_0", "pin": "Pin"}[fault]
            mesh = (
                front
                if name == "Front"
                else UsdGeom.Mesh(block.GetChild("Visual").GetChild(name))
            )
            points = mesh.GetPointsAttr().Get()
            points[0] += Gf.Vec3f(0.001, 0, 0)
            mesh.GetPointsAttr().Set(points)
        case "inverted":
            indices = seat.GetFaceVertexIndicesAttr()
            indices.Set(list(reversed(indices.Get())))
        case "open":
            band = UsdGeom.Mesh(block.GetChild("Visual").GetChild("Band0"))
            band.GetHoleIndicesAttr().Set([0])
        case "guide":
            UsdGeom.Mesh(bay.GetChild("Rear")).AddTranslateOp().Set((0, 0.001, 0))
    edited = tmp_path / "edited.usda"
    assert stage.GetRootLayer().Export(str(edited))
    with pytest.raises(ValueError, match=message):
        check(edited)


def test_depth_moves_the_end_faces_without_scaling_the_trim(tmp_path: Path) -> None:
    from pxr import Usd, UsdGeom

    from .receiver import build

    original = tmp_path / "original.usda"
    shallow = tmp_path / "shallow.usda"
    deep = tmp_path / "deep.usda"
    build(original)
    build(shallow, depth_m=0.480)
    assert shallow.read_bytes() == original.read_bytes()
    build(deep, depth_m=0.496)
    first = Usd.Stage.Open(str(shallow))
    second = Usd.Stage.Open(str(deep))
    block = second.GetPrimAtPath("/Lift/Block")
    assert block.GetCustomDataByKey("revision") == 2
    scale = block.GetChild("Proxy").GetAttribute("xformOp:scale").Get()
    assert tuple(scale) == pytest.approx((0.496, 0.720, 0.300))
    assert tuple(block.GetAttribute("physics:diagonalInertia").Get()) == pytest.approx(
        (0.6084, 0.336016, 0.764416)
    )

    for prim in first.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        before = UsdGeom.Mesh(prim)
        after = UsdGeom.Mesh.Get(second, prim.GetPath())
        assert before.GetDisplayColorAttr().Get() == after.GetDisplayColorAttr().Get()
        # Every affected vertex moves 8 mm away from the local mid-plane.
        moves = prim.GetName().startswith(("Casting", "Band", "Rivet", "Plate", "Mark"))
        for point, actual in zip(
            before.GetPointsAttr().Get(), after.GetPointsAttr().Get(), strict=True
        ):
            x, y, z = point
            if moves:
                x += 0.008 if x > 0 else -0.008
            assert tuple(actual) == pytest.approx((x, y, z), abs=5e-6)


def test_depth_choice_rejects_other_sizes_and_a_second_fault(tmp_path: Path) -> None:
    from .receiver import build

    path = tmp_path / "bad.usda"
    for depth in (0.488, 496, float("nan")):
        with pytest.raises(ValueError, match="depth"):
            build(path, depth_m=depth)
    with pytest.raises(ValueError, match="obstructed"):
        build(path, depth_m=0.496, obstructed=True)
    assert not path.exists()


@pytest.mark.parametrize("moved", [False, True], ids=["home", "common-yaw"])
def test_deeper_block_fails_fit_in_the_unchanged_receiver(
    tmp_path: Path, moved: bool
) -> None:
    from .check_receiver import check
    from .receiver import build

    sample = tmp_path / "deep.usda"
    build(sample, depth_m=0.496, moved=moved)
    with pytest.raises(ValueError, match="Insufficient guide clearance") as error:
        check(sample)
    report = str(error.value)
    assert (
        "Front: Rivet0_0, Rivet0_1, Rivet1_0, Rivet1_1 -4.000 mm (proxy +4.000 mm)"
        in report
    )
    assert "Rear: Band0, Band1 +1.000 mm (proxy +4.000 mm)" in report
    assert "Seat: Band0, Band1 +0.000 mm (proxy +3.000 mm)" in report
    for side in ("Left", "Right"):
        assert f"{side}: Casting +10.000 mm (proxy +10.000 mm)" in report


@pytest.mark.parametrize(
    "fault, message",
    [
        ("proxy", "Proxy.*scale"),
        ("shear", "Proxy.*vertex"),
        ("mass", "Block.*inertia"),
        ("eye", "Eye.*position"),
        ("revision", "revision"),
        ("mislabelled", "Block.*inertia"),
        ("instance", "Block.*instanceId"),
        ("wider", "Front.*vertex"),
        ("Casting", "Casting.*vertex"),
        ("Band1", "Band1.*vertex"),
        ("Rivet1_1", "Rivet1_1.*vertex"),
        ("Plate", "Plate.*vertex"),
        ("Mark2", "Mark2.*vertex"),
        ("Lug", "Lug.*vertex"),
        ("Pin", "Pin.*vertex"),
    ],
)
def test_expected_clash_cannot_hide_a_design_error(
    tmp_path: Path, fault: str, message: str
) -> None:
    from pxr import Gf, Usd, UsdGeom

    from .check_receiver import check
    from .receiver import build

    source = tmp_path / "deep.usda"
    build(source, depth_m=0.496, moved=True)
    stage = Usd.Stage.Open(str(source))
    block = stage.GetPrimAtPath("/Lift/Block")
    match fault:
        case "proxy":
            block.GetChild("Proxy").GetAttribute("xformOp:scale").Set((0.48, 0.72, 0.3))
        case "shear":
            # Three 4 µm basis errors shift a corner by 6 µm but bounds by 2 µm.
            cube = UsdGeom.Cube(block.GetChild("Proxy"))
            matrix = Gf.Matrix4d().SetScale(Gf.Vec3d(0.495996, 0.72, 0.30))
            matrix[1, 0] = matrix[2, 0] = 4e-6
            cube.MakeMatrixXform().Set(matrix)
        case "mass":
            block.GetAttribute("physics:diagonalInertia").Set((0.6084, 0.3204, 0.7488))
        case "eye":
            block.GetChild("Eye").GetAttribute("xformOp:translate").Set(
                (0.008, -0.06, 0.20)
            )
        case "revision":
            block.SetCustomDataByKey("revision", 2.0)
        case "mislabelled":
            block.SetCustomDataByKey("revision", 1)
        case "instance":
            block.SetCustomDataByKey("instanceId", "block.02")
        case "wider":
            for name, shift in (("Front", -0.008), ("Rear", 0.008)):
                guide = UsdGeom.Mesh.Get(stage, "/Lift/Receiver/" + name)
                guide.AddTranslateOp().Set((0, shift, 0))
        case "Lug" | "Pin":
            mesh = UsdGeom.Mesh(block.GetChild("Visual").GetChild(fault))
            mesh.AddTranslateOp().Set((0, 0.001, 0))
        case _:
            # Substitute the actual r1 vertices, leaving the other rivets in place.
            original = tmp_path / "original.usda"
            build(original)
            first = Usd.Stage.Open(str(original))
            path = "/Lift/Block/Visual/" + fault
            points = UsdGeom.Mesh.Get(first, path).GetPointsAttr().Get()
            UsdGeom.Mesh.Get(stage, path).GetPointsAttr().Set(points)
    edited = tmp_path / "edited.usda"
    assert stage.GetRootLayer().Export(str(edited))
    with pytest.raises(ValueError, match=message):
        check(edited)


@pytest.mark.parametrize("depth", [0.480, 0.496])
def test_bevel_is_checked_against_the_design_not_just_the_extrema(
    tmp_path: Path, depth: float
) -> None:
    from pxr import Gf, Usd, UsdGeom

    from .check_receiver import check
    from .receiver import build

    source = tmp_path / "sample.usda"
    build(source, depth_m=depth)
    stage = Usd.Stage.Open(str(source))
    casting = UsdGeom.Mesh.Get(stage, "/Lift/Block/Visual/Casting")
    # A 4 µm mesh shift and a 4 µm bevel edit put two vertices 8 µm out.
    casting.AddTranslateOp().Set((4e-6, 0, 0))
    points = casting.GetPointsAttr().Get()
    for index in (0, 8):
        points[index] += Gf.Vec3f(4e-6, 0, 0)
    casting.GetPointsAttr().Set(points)
    edited = tmp_path / "edited.usda"
    assert stage.GetRootLayer().Export(str(edited))
    with pytest.raises(ValueError, match="Casting.*vertex"):
        check(edited)
