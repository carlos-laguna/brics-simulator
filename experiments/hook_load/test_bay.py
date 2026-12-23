"""Build and inspect the static bay with the optional OpenUSD bindings."""

import os
from importlib.util import find_spec
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("BRICS_RUN_USD_TESTS") != "1" and find_spec("pxr") is None,
    reason="Install usd-core to run the placement bay checks",
)


def test_bay_keeps_one_suspension_and_lowers_only_the_receiver(tmp_path: Path) -> None:
    from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils

    from .bay import write_layer
    from .check import check
    from .check_receiver import check as check_receiver

    source = tmp_path / "bay.usda"
    write_layer(source)
    original = source.read_bytes()
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(source))
    assert len(layers) == 1 and not assets and not unresolved
    stage = Usd.Stage.Open(str(source))
    assert sum(p.IsA(UsdGeom.Mesh) for p in stage.Traverse()) == 37
    assert {
        str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)
    } == {"/Lift/Rig/Hook", "/Lift/Block"}
    for name, expected in (
        ("Rig/Hook/Mount", (0, 0, 1.98)),
        ("Block", (0.43, 0, 0.80)),
        ("Receiver", (0.43, 0, 0.147)),
        ("Frame", (-0.42, 0, 0.127)),
        ("Floor", (0.20, 0, 0.127)),
    ):
        node = UsdGeom.Xform.Get(stage, "/Lift/" + name)
        world = node.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        assert tuple(world.ExtractTranslation()) == pytest.approx(expected, abs=5e-6)
    with pytest.raises(ValueError, match="meshes"):
        check(source)
    with pytest.raises(ValueError, match="rigid bodies"):
        check_receiver(source)
    with pytest.raises(FileExistsError):
        write_layer(source)
    assert source.read_bytes() == original
    with pytest.raises(ValueError, match="usda"):
        write_layer(tmp_path / "bay.svg")
