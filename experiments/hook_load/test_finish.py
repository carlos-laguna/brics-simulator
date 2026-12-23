"""Check the optional paint against the original saved receiver."""

import os
from importlib.util import find_spec
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("BRICS_RUN_USD_TESTS") != "1" and find_spec("pxr") is None,
    reason="Install usd-core to inspect the saved finish",
)


@pytest.mark.parametrize("moved", [False, True], ids=["home", "common-yaw"])
@pytest.mark.parametrize("depth_m", [0.480, 0.496])
def test_only_the_casting_gets_paint(
    tmp_path: Path, depth_m: float, moved: bool
) -> None:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

    from .finish import check, write
    from .receiver import build

    source = tmp_path / "original.usda"
    build(source, depth_m=depth_m, moved=moved)
    original = source.read_bytes()
    assert b"material:binding" not in original

    for roughness in (0.25, 0.75):
        target = tmp_path / f"paint-{roughness}.usda"
        write(source, target, roughness=roughness)
        check(source, target, roughness=roughness)
        assert source.read_bytes() == original
        stage = Usd.Stage.Open(str(target))
        painted = []
        for prim in stage.Traverse():
            assert not prim.HasAPI(UsdPhysics.MaterialAPI)
            if not prim.IsA(UsdGeom.Gprim):
                continue
            api = UsdShade.MaterialBindingAPI(prim)
            for purpose in ("physics", "full", ""):
                assert not api.ComputeBoundMaterial(purpose)[0]
            material, binding = api.ComputeBoundMaterial("preview")
            if material:
                painted.append(str(prim.GetPath()))
                assert binding.GetPrim() == prim
                assert material.GetPath() == "/Lift/Paint"
                shader, name, kind = material.ComputeSurfaceSource()
                assert (name, kind) == ("surface", UsdShade.AttributeType.Output)
                assert shader.GetPath() == "/Lift/Paint/Surface"
                assert shader.GetIdAttr().Get() == "UsdPreviewSurface"
                assert shader.GetInput("diffuseColor").Get() == Gf.Vec3f(
                    0.025, 0.335, 0.395
                )
                assert shader.GetInput("roughness").Get() == roughness
                assert shader.GetInput("metallic").Get() == 0
        assert painted == ["/Lift/Block/Visual/Casting"]

        # Undo just the three additions, independently of the writer.
        casting = stage.GetPrimAtPath(painted[0])
        assert casting.GetAppliedSchemas() == ["MaterialBindingAPI"]
        assert casting.ClearMetadata("apiSchemas")
        assert casting.RemoveProperty("material:binding:preview")
        assert stage.RemovePrim("/Lift/Paint")
        assert stage.GetRootLayer().ExportToString().encode() == original


def test_write_requires_an_unpainted_receiver_and_a_new_usda(tmp_path: Path) -> None:
    from pxr import Usd

    from .build import build as suspension
    from .finish import write
    from .receiver import build

    source = tmp_path / "original.usda"
    target = tmp_path / "paint.usda"
    build(source)
    original = source.read_bytes()
    for value in (0.5, float("nan"), -1.0):
        with pytest.raises(ValueError, match="roughness"):
            write(source, target, roughness=value)
    with pytest.raises(ValueError, match=".usda"):
        write(source, target.with_suffix(".svg"), roughness=0.25)
    with pytest.raises(FileExistsError):
        write(source, source, roughness=0.25)
    lift, clash = tmp_path / "lift.usda", tmp_path / "clash.usda"
    suspension(lift)
    build(clash, obstructed=True)
    with pytest.raises(ValueError, match="rigid bodies"):
        write(lift, target, roughness=0.25)
    with pytest.raises(ValueError, match="Front vertex"):
        write(clash, target, roughness=0.25)
    assert not target.exists()

    # A stage in memory can have newer edits than the saved layer.
    stage = Usd.Stage.Open(str(source))
    stage.GetDefaultPrim().SetCustomDataByKey("pose", "unsaved")
    write(source, target, roughness=0.25)
    assert b"unsaved" not in target.read_bytes()
    with pytest.raises(ValueError, match="unpainted"):
        write(target, tmp_path / "again.usda", roughness=0.75)
    assert source.read_bytes() == original


def test_check_reads_the_saved_roughness(tmp_path: Path) -> None:
    from pxr import Usd, UsdShade

    from .finish import check, write
    from .receiver import build

    source, target = tmp_path / "base.usda", tmp_path / "paint.usda"
    build(source)
    write(source, target, roughness=0.25)
    saved = target.read_bytes()
    stage = Usd.Stage.Open(str(target))
    UsdShade.Shader.Get(stage, "/Lift/Paint/Surface").GetInput("roughness").Set(0.75)
    check(source, target, roughness=0.25)
    with pytest.raises(ValueError, match="roughness"):
        check(source, target, roughness=0.75)
    assert target.read_bytes() == saved


@pytest.mark.parametrize(
    "edit, reason",
    [
        ("unbound", "preview binding"),
        ("override", "preview binding"),
        ("disconnected", "surface output"),
        ("other output", "surface output"),
        ("wrong node", "surface output"),
        ("driven", "roughness"),
        ("value", "roughness"),
        ("metal", "metallic"),
        ("tint", "diffuseColor"),
    ],
)
def test_shader_presence_does_not_prove_a_finish(
    tmp_path: Path, edit: str, reason: str
) -> None:
    from pxr import Sdf, Usd, UsdShade

    from .finish import check, write
    from .receiver import build

    source, target = tmp_path / "base.usda", tmp_path / "paint.usda"
    build(source)
    write(source, target, roughness=0.75)
    check(source, target, roughness=0.75)
    stage = Usd.Stage.Open(str(target))
    paint = UsdShade.Material.Get(stage, "/Lift/Paint")
    shader = UsdShade.Shader.Get(stage, "/Lift/Paint/Surface")
    visual = stage.GetPrimAtPath("/Lift/Block/Visual")
    if edit == "unbound":
        UsdShade.MaterialBindingAPI(visual.GetChild("Casting")).UnbindDirectBinding(
            "preview"
        )
    elif edit == "override":
        other = UsdShade.Material.Define(stage, "/Lift/Other")
        UsdShade.MaterialBindingAPI.Apply(visual).Bind(
            other, UsdShade.Tokens.strongerThanDescendants, "preview"
        )
        assert visual.GetChild("Casting").GetRelationship(
            "material:binding:preview"
        ).GetTargets() == [paint.GetPath()]
    elif edit == "disconnected":
        paint.GetSurfaceOutput().DisconnectSource()
    elif edit == "other output":
        other_output = shader.CreateOutput("other", Sdf.ValueTypeNames.Token)
        paint.GetSurfaceOutput().ConnectToSource(other_output)
    elif edit == "wrong node":
        shader.GetIdAttr().Set("Other")
    elif edit == "driven":
        driver = paint.CreateInput("driver", Sdf.ValueTypeNames.Float)
        driver.Set(0.25)
        shader.GetInput("roughness").ConnectToSource(driver)
    elif edit == "value":
        shader.GetInput("roughness").Set(1.5)
    elif edit == "metal":
        shader.GetInput("metallic").Set(1)
    else:
        shader.GetInput("diffuseColor").Set((1, 0, 0))
    assert stage.GetRootLayer().Save()
    with pytest.raises(ValueError, match=reason):
        check(source, target, roughness=0.75)


@pytest.mark.parametrize(
    "edit", ["band", "proxy", "physics", "mass", "metadata", "off-plane"]
)
def test_finish_rejects_other_edits_even_when_the_expected_clash_remains(
    tmp_path: Path, edit: str
) -> None:
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade

    from .check_receiver import check as fit
    from .finish import check, write
    from .receiver import build
    from .section import measure

    source, target = tmp_path / "deep.usda", tmp_path / "paint.usda"
    build(source, depth_m=0.496, moved=True)
    write(source, target, roughness=0.25)
    check(source, target, roughness=0.25)
    stage = Usd.Stage.Open(str(target))
    block = stage.GetPrimAtPath("/Lift/Block")
    band = block.GetChild("Visual").GetChild("Band1")
    material = UsdShade.Material.Get(stage, "/Lift/Paint")
    if edit == "off-plane":
        # A 1 µm shift passes the coordinate budget and misses the section.
        UsdGeom.Mesh(band).AddTranslateOp().Set((0, 1e-6, 0))
    elif edit == "mass":
        UsdPhysics.MassAPI(block).GetMassAttr().Set(13)
    elif edit == "metadata":
        block.SetCustomDataByKey("extra", 1)
    elif edit == "physics":
        UsdShade.MaterialBindingAPI.Apply(block).Bind(
            material, materialPurpose="physics"
        )
    else:
        part = band if edit == "band" else block.GetChild("Proxy")
        UsdShade.MaterialBindingAPI.Apply(part).Bind(
            material, materialPurpose="preview"
        )
    assert stage.GetRootLayer().Save()
    if edit != "mass":
        with pytest.raises(ValueError, match=r"(?s)Insufficient guide.*-4\.000 mm"):
            fit(target)
        assert measure(target).parts == measure(source).parts
    with pytest.raises(ValueError, match="outside the finish"):
        check(source, target, roughness=0.25)


def test_a_band_must_not_inherit_the_new_binding(tmp_path: Path) -> None:
    from pxr import Usd

    from .finish import write
    from .receiver import build

    source = tmp_path / "base.usda"
    build(source)
    stage = Usd.Stage.Open(str(source))
    band = stage.GetPrimAtPath("/Lift/Block/Visual/Band1")
    # Local mesh properties win, so the unpainted block still passes fit.
    assert band.GetInherits().AddInherit("/Lift/Block/Visual/Casting")
    assert stage.GetRootLayer().Save()
    target = tmp_path / "paint.usda"
    with pytest.raises(ValueError, match="Band1"):
        write(source, target, roughness=0.25)
    assert not target.exists()


def test_finish_command_checks_a_copy_in_a_fresh_process(tmp_path: Path) -> None:
    import subprocess
    import sys

    from .receiver import build

    source, target = tmp_path / "original.usda", tmp_path / "paint.usda"
    build(source)
    command = [
        sys.executable,
        "-O",
        "-m",
        "experiments.hook_load.finish",
        str(source),
        str(target),
        "--roughness",
    ]
    subprocess.run([*command, "0.25"], check=True)
    assert target.is_file()
    saved = target.read_bytes()
    result = subprocess.run(
        [*command, "0.25", "--check"], check=True, capture_output=True, text=True
    )
    assert "/Lift/Block/Visual/Casting" in result.stdout
    assert "roughness 0.25" in result.stdout
    wrong = subprocess.run(
        [*command, "0.75", "--check"], check=False, capture_output=True, text=True
    )
    assert wrong.returncode == 1 and "roughness" in wrong.stderr
    assert target.read_bytes() == saved
