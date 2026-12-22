"""Check the saved layer and section with the optional OpenUSD bindings."""

import os
from importlib.util import find_spec
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("BRICS_RUN_USD_TESTS") != "1" and find_spec("pxr") is None,
    reason="Install usd-core to inspect the saved receiver",
)


@pytest.mark.parametrize("moved", [False, True], ids=["home", "common-yaw"])
@pytest.mark.parametrize("revision, half_m", [(1, 0.240), (2, 0.248)])
def test_section_crosses_just_one_band_and_its_two_rivets(
    tmp_path: Path, moved: bool, revision: int, half_m: float
) -> None:
    from .receiver import build
    from .section import measure

    source = tmp_path / "sample.usda"
    build(source, depth_m=2 * half_m, moved=moved)
    section = measure(source)
    assert section.revision == revision
    assert section.pose == ("moved" if moved else "home")
    # At local y = −270 mm the cut misses the bevels and bisects the caps.
    h = half_m
    expected = {
        "Front": (-0.272, -0.252, 0.647, 1.067),
        "Rear": (0.252, 0.272, 0.647, 1.067),
        "Seat": (-0.272, 0.272, 0.627, 0.647),
        "Casting": (-h, h, 0.650, 0.950),
        "Proxy": (-h, h, 0.650, 0.950),
        "Band0": (-h - 0.003, h + 0.003, 0.647, 0.953),
        "Rivet0_0": (-h - 0.008, -h - 0.003, 0.684, 0.708),
        "Rivet0_1": (-h - 0.008, -h - 0.003, 0.892, 0.916),
    }
    assert section.parts.keys() == expected.keys()
    for name, part in section.parts.items():
        limits = (part.front_m, part.rear_m, part.bottom_m, part.top_m)
        assert limits == pytest.approx(expected[name], abs=5e-6)


@pytest.mark.parametrize(
    "edit, diagnostic",
    [
        ("stale", "Band1 vertex"),
        ("tag", "revision"),
        ("shift", "Front vertex"),
        ("cap", "Rivet0_0 section"),
        ("obstructed", "Front vertex"),
        ("suspension", "rigid bodies"),
    ],
)
def test_section_requires_the_complete_receiver_design(
    tmp_path: Path, edit: str, diagnostic: str
) -> None:
    from pxr import Usd, UsdGeom

    from .build import build as suspension
    from .receiver import build
    from .section import measure

    source = tmp_path / "sample.usda"
    if edit == "suspension":
        suspension(source)
    elif edit == "obstructed":
        build(source, obstructed=True)
    else:
        original = tmp_path / "original.usda"
        build(original, depth_m=0.496)
        stage = Usd.Stage.Open(str(original))
        block = stage.GetPrimAtPath("/Lift/Block")
        if edit == "tag":
            block.SetCustomDataByKey("revision", 3)
        elif edit == "cap":
            # Each coordinate passes, but shifting across the polygon slants
            # the lower intersection upwards by another 0.48 µm.
            cap = UsdGeom.Mesh.Get(stage, "/Lift/Block/Visual/Rivet0_0")
            cap.AddTranslateOp().Set((0, -4.9e-6, 4.9e-6))
        elif edit == "shift":
            front = UsdGeom.Mesh.Get(stage, "/Lift/Receiver/Front")
            front.AddTranslateOp().Set((0, 0.001, 0))
        else:
            # Replace an off-plane band with the original, shorter part.
            shallow = tmp_path / "shallow.usda"
            build(shallow)
            first = Usd.Stage.Open(str(shallow))
            path = "/Lift/Block/Visual/Band1"
            points = UsdGeom.Mesh.Get(first, path).GetPointsAttr().Get()
            UsdGeom.Mesh.Get(stage, path).GetPointsAttr().Set(points)
        assert stage.GetRootLayer().Export(str(source))
    with pytest.raises(ValueError, match=diagnostic):
        measure(source)
