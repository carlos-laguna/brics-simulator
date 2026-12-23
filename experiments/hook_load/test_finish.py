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

    from .finish import write
    from .receiver import build

    source = tmp_path / "original.usda"
    build(source, depth_m=depth_m, moved=moved)
    original = source.read_bytes()
    assert b"material:binding" not in original

    for roughness in (0.25, 0.75):
        target = tmp_path / f"paint-{roughness}.usda"
        write(source, target, roughness=roughness)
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
