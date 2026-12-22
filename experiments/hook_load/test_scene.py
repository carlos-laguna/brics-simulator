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
