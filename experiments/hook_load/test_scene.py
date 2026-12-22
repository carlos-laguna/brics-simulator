"""Exercise actual USDA exports with the optional OpenUSD bindings."""

import os
from importlib.util import find_spec
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("BRICS_RUN_USD_TESTS") != "1" and find_spec("pxr") is None,
    reason="Install usd-core to run the hook and load export checks",
)


def test_build_writes_one_standalone_scene_without_overwriting(tmp_path: Path) -> None:
    from pxr import Usd, UsdGeom, UsdUtils

    from .build import build

    target = tmp_path / "lift.usda"
    build(target)
    original = target.read_bytes()
    assert original.startswith(b"#usda")
    stage = Usd.Stage.Open(str(target))
    assert stage.GetDefaultPrim().GetName() == "Lift"
    assert sum(prim.IsA(UsdGeom.Mesh) for prim in stage.Traverse()) == 24
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(target))
    assert len(layers) == 1 and not assets and not unresolved
    with pytest.raises(FileExistsError):
        build(target)
    assert target.read_bytes() == original
    with pytest.raises(ValueError, match="usda"):
        build(tmp_path / "lift.usdc")


@pytest.mark.parametrize(
    "fault, message",
    [
        ("lost", "rigid bodies.*Block"),
        ("frozen", "Block.*kinematic"),
        ("world", "Sling.*body1.*Block"),
        ("seat", "Seat.*local"),
        ("eye", "Eye.*local"),
        ("maximum", "Sling maximum"),
        ("minimum", "Sling minimum"),
        ("excluded", "Sling.*exclusion"),
        ("support", "Support.*body0"),
        ("scale", "metersPerUnit"),
        ("proxy", "Block/Proxy"),
        ("visual", "Casting"),
        ("pin", "Hook/Visual/Pin"),
        ("rotation", "Block.*rotation"),
        ("nonunit", "Block.*rotation"),
        ("mass", "Block.*mass"),
        ("frame", "Eye.*frame"),
        ("accumulated", "Eye frame world"),
        ("trim", "mass properties"),
        ("blocked", "Sling maximum"),
        ("open", "Casting.*closed"),
        ("extra", "unexpected geometry"),
        ("gravity", "physics scenes"),
    ],
)
def test_check_rejects_an_edited_export(
    tmp_path: Path, fault: str, message: str
) -> None:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from .build import build
    from .check import check

    good = tmp_path / "original.usda"
    build(good)
    check(good)

    stage = Usd.Stage.Open(str(good))
    block = stage.GetPrimAtPath("/Lift/Block")
    sling = stage.GetPrimAtPath("/Lift/Sling")
    match fault:
        case "lost":
            stage.RemovePrim("/Lift/Block")
        case "frozen":
            block.GetAttribute("physics:kinematicEnabled").Set(True)
        case "world":
            # Both bodies and both joints still exist.
            sling.GetRelationship("physics:body1").SetTargets([])
        case "seat":
            sling.GetAttribute("physics:localPos0").Set((0.04, 0.001, -0.2))
        case "eye":
            sling.GetAttribute("physics:localPos1").Set((0.001, -0.06, 0.2))
        case "maximum":
            sling.GetAttribute("physics:maxDistance").Set(-1)
        case "minimum":
            sling.GetAttribute("physics:minDistance").Set(0)
        case "excluded":
            sling.GetAttribute("physics:excludeFromArticulation").Set(False)
        case "support":
            support = stage.GetPrimAtPath("/Lift/Rig/Support")
            support.GetRelationship("physics:body0").SetTargets(["/Lift/Block"])
        case "scale":
            UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        case "proxy":
            block.GetChild("Proxy").GetAttribute("xformOp:scale").Set((0.48, 0.70, 0.3))
        case "visual" | "pin":
            path = (
                "/Lift/Block/Visual/Casting"
                if fault == "visual"
                else "/Lift/Rig/Hook/Visual/Pin"
            )
            UsdGeom.Mesh.Get(stage, path).AddTranslateOp().Set((0.001, 0, 0))
        case "rotation":
            block.GetAttribute("xformOp:orient").Set(Gf.Quatf(1))
        case "nonunit":
            # The composed transform can normalise this to the intended quarter turn.
            block.GetAttribute("xformOp:orient").Set(Gf.Quatf(0.70710678, 0, 0, 1))
        case "mass":
            block.GetAttribute("physics:mass").Set(2)
        case "frame":
            block.GetChild("Eye").GetAttribute("xformOp:translate").Set((0, 0, 0.2))
        case "accumulated":
            # Each local offset passes, but together they move Eye by 8 µm in Y.
            block.GetAttribute("xformOp:translate").Set((0.43, 4e-6, 0.8))
            block.GetChild("Eye").GetAttribute("xformOp:translate").Set(
                (4e-6, -0.06, 0.2)
            )
        case "trim":
            trim = block.GetChild("Visual").GetChild("Plate")
            UsdPhysics.MassAPI.Apply(trim).CreateMassAttr(3)
        case "blocked":
            sling.GetAttribute("physics:maxDistance").Block()
        case "open":
            # All vertex bounds survive when only a single triangle is drawn.
            mesh = UsdGeom.Mesh.Get(stage, "/Lift/Block/Visual/Casting")
            mesh.GetFaceVertexCountsAttr().Set([3])
            mesh.GetFaceVertexIndicesAttr().Set([0, 1, 2])
        case "extra":
            UsdGeom.Cube.Define(stage, "/Lift/Extra")
        case "gravity":
            UsdPhysics.Scene.Define(stage, "/Lift/Second")

    bad = tmp_path / "edited.usda"
    assert stage.GetRootLayer().Export(str(bad))
    with pytest.raises(ValueError, match=message):
        check(bad)
