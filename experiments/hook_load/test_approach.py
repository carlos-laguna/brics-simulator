"""Reopen the six standalone block placements with OpenUSD."""

import os
from importlib.util import find_spec
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("BRICS_RUN_USD_TESTS") != "1" and find_spec("pxr") is None,
    reason="Install usd-core to inspect the approach samples",
)


def test_only_the_r1_block_moves_between_samples(tmp_path: Path) -> None:
    from pxr import Usd, UsdGeom

    from .approach import build
    from .receiver import build as seated

    folder = tmp_path / "poses"
    build(folder)
    reference = tmp_path / "seated.usda"
    seated(reference)
    assert len(list(folder.iterdir())) == 6
    for height in (500, 400, 320):
        for prefix, y in (("aligned", 0), ("offset", -0.008)):
            pose = f"{prefix}-{height}"
            layer = folder / f"{pose}.usda"
            stage = Usd.Stage.Open(str(layer))
            root = stage.GetDefaultPrim()
            assert root.GetCustomDataByKey("pose") == pose
            block = UsdGeom.Xform.Get(stage, "/Lift/Block")
            position = block.GetLocalTransformation().ExtractTranslation()
            assert tuple(position) == pytest.approx((0.43, y, 0.8 + height / 1000))
            # Undo just the label and the translation to recover the whole layer.
            root.SetCustomDataByKey("pose", "home")
            block.GetPrim().GetAttribute("xformOp:translate").Set((0.43, 0, 0.8))
            assert stage.GetRootLayer().ExportToString() == reference.read_text()

    sentinel = folder / "aligned-500.usda"
    sentinel.write_text("keep")
    with pytest.raises(FileExistsError):
        build(folder)
    assert sentinel.read_text() == "keep"
