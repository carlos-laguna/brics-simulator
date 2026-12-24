"""Reopen standalone block placements with OpenUSD."""

import math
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


@pytest.fixture
def poses(tmp_path: Path) -> Path:
    """Write an intact set for each independent check."""
    from .approach import build

    folder = tmp_path / "poses"
    build(folder)
    return folder


@pytest.mark.parametrize("offset", [False, True], ids=["aligned", "offset"])
@pytest.mark.parametrize("height", [500, 400, 320])
def test_only_features_at_guide_height_limit_fit(
    poses: Path, height: int, offset: bool
) -> None:
    from .check_approach import check
    from .check_receiver import check as seated

    pose = f"{'offset' if offset else 'aligned'}-{height}"
    layer = poses / f"{pose}.usda"
    original = layer.read_bytes()
    with pytest.raises(ValueError, match="pose"):
        seated(layer)
    if height == 320 and offset:
        with pytest.raises(ValueError, match="Insufficient guide clearance") as error:
            check(layer)
        report = str(error.value)
    else:
        report = check(layer)
    assert layer.read_bytes() == original
    assert pose in report
    assert f"Seat: Band0, Band1 +{height}.000 mm (proxy +{height + 3}.000 mm)" in report
    assert f"band bottom {height - 420:+}.000 mm" in report
    assert f"lower rivets {height - 383:+}.000 mm" in report
    assert f"upper rivets +{height - 175}.000 mm" in report
    if height == 500:
        for face in ("Front", "Rear", "Left", "Right"):
            assert f"{face}: no coverage (proxy no coverage)" in report
        return

    front = "Band0, Band1" if height == 400 else "Rivet0_0, Rivet1_0"
    gap = (9 if height == 400 else 4) - 8 * offset
    proxy = 12 - 8 * offset
    state = "overlap" if gap < 0 else "clear"
    assert f"Front: {front} {gap:+}.000 mm (proxy +{proxy}.000 mm) {state}" in report
    rear = 9 + 8 * offset
    assert f"Rear: Band0, Band1 +{rear}.000 mm (proxy +{rear + 3}.000 mm)" in report
    for face in ("Left", "Right"):
        assert f"{face}: Casting +10.000 mm (proxy +10.000 mm)" in report


@pytest.mark.parametrize(
    "fault, reason",
    [
        ("guide", "Rear vertex"),
        ("double", "Lift position"),
        ("root", "Lift.*identity"),
        ("units", "metersPerUnit"),
        ("missing_kg", "kilogramsPerUnit"),
        ("trim", "Rivet1_1 vertex"),
        ("proxy", "Proxy.*scale"),
        ("extent", "Plate extent"),
        ("proxy_extent", "Proxy extent"),
        ("inertia", "Block inertia"),
        ("eye", "Eye position"),
        ("pose", "Block position"),
        ("unknown", "pose"),
        ("axis", "Block position"),
        ("height", "Block position"),
        ("sling", "inventory"),
        ("skew", "axis-aligned"),
        ("crossed", "Front.*convex"),
    ],
)
def test_expected_overlap_cannot_mask_invalid_geometry(
    poses: Path, fault: str, reason: str
) -> None:
    from pxr import Usd, UsdGeom, UsdPhysics

    from .check_approach import check

    layer = poses / "offset-320.usda"
    stage = Usd.Stage.Open(str(layer))
    root = stage.GetDefaultPrim()
    block = root.GetChild("Block")
    visual = block.GetChild("Visual")
    rear = root.GetChild("Receiver").GetChild("Rear")
    match fault:
        case "guide":
            UsdGeom.Mesh(rear).AddTranslateOp().Set((0, 0.001, 0))
        case "double":
            UsdGeom.Xform(root).AddTranslateOp().Set((0, -0.008, 0.32))
        case "root":
            UsdGeom.Xform(root).AddTranslateOp().Set((4e-6, 0, 0))
            UsdGeom.Mesh(rear).AddTranslateOp().Set((4e-6, 0, 0))
        case "units":
            UsdGeom.SetStageMetersPerUnit(stage, 0.001)
        case "missing_kg":
            stage.ClearMetadata("kilogramsPerUnit")
        case "trim":
            UsdGeom.Mesh(visual.GetChild("Rivet1_1")).AddTranslateOp().Set(
                (0.008, 0, 0)
            )
        case "proxy":
            block.GetChild("Proxy").GetAttribute("xformOp:scale").Set(
                (0.496, 0.72, 0.3)
            )
        case "extent":
            visual.GetChild("Plate").GetAttribute("extent").Clear()
        case "proxy_extent":
            block.GetChild("Proxy").GetAttribute("extent").Set(
                [(-1, -1, -1), (1, 1, 1)]
            )
        case "inertia":
            block.GetAttribute("physics:diagonalInertia").Set(
                (0.6084, 0.336016, 0.764416)
            )
        case "eye":
            block.GetChild("Eye").GetAttribute("xformOp:translate").Set((0, 0, 0.2))
        case "pose":
            root.SetCustomDataByKey("pose", "aligned-320")
        case "unknown":
            root.SetCustomDataByKey("pose", "other")
        case "axis":
            block.GetAttribute("xformOp:translate").Set((0.422, 0, 1.12))
        case "height":
            block.GetAttribute("xformOp:translate").Set((0.43, -0.008, 1.121))
        case "sling":
            UsdPhysics.DistanceJoint.Define(stage, "/Lift/Sling")
        case "crossed":
            # Opposite bow ties use every vertex and pair every edge, but
            # replace the walls with four self-intersecting end faces.
            front = UsdGeom.Mesh.Get(stage, "/Lift/Receiver/Front")
            front.GetFaceVertexCountsAttr().Set([4] * 4)
            front.GetFaceVertexIndicesAttr().Set(
                [0, 3, 1, 2, 2, 1, 3, 0, 4, 5, 7, 6, 6, 7, 5, 4]
            )
        case "skew":
            # All vertices stay within 5 µm but the face is no longer parallel.
            UsdGeom.Mesh(rear).AddRotateXOp().Set(0.0003)

    # Keep the clean file distinct from both the live stage and the edited copy.
    edited = poses / "edited.usda"
    stage.GetRootLayer().Export(str(edited))
    with pytest.raises(ValueError, match="Insufficient guide clearance"):
        check(layer)
    with pytest.raises(ValueError, match=reason) as error:
        check(edited)
    assert "Insufficient guide clearance" not in str(error.value)


def test_saved_guide_position_changes_the_report_before_rounding(poses: Path) -> None:
    from pxr import Usd, UsdGeom

    from .check_approach import check

    layer = poses / "offset-400.usda"
    stage = Usd.Stage.Open(str(layer))
    front = UsdGeom.Mesh.Get(stage, "/Lift/Receiver/Front")
    op = front.AddTranslateOp()
    op.Set((0, 4e-6, 0))
    stage.GetRootLayer().Save()
    op.Set((0, 6e-6, 0))
    assert "Band0, Band1 +0.996 mm (proxy +3.996 mm)" in check(layer)
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError, match="Front vertex"):
        check(layer)


def test_yaw_turns_only_the_block_about_its_centre(tmp_path: Path) -> None:
    from pxr import Gf, Usd, UsdGeom

    from .approach import build

    folder = tmp_path / "turns"
    build(folder, yaw=True)
    assert len(list(folder.iterdir())) == 2
    build(tmp_path / "control")
    aligned = tmp_path / "control/aligned-320.usda"
    original = Usd.Stage.Open(str(aligned))
    orient = original.GetPrimAtPath("/Lift/Block").GetAttribute("xformOp:orient")
    for sign, label in ((1, "positive"), (-1, "negative")):
        pose = f"yaw-{label}-320"
        stage = Usd.Stage.Open(str(folder / f"{pose}.usda"))
        root = stage.GetDefaultPrim()
        assert root.GetCustomDataByKey("pose") == pose
        block = root.GetChild("Block")
        matrix = UsdGeom.Xform(block).GetLocalTransformation()
        c, s = math.cos(0.020), sign * math.sin(0.020)
        for axis, expected in ((0, (-s, c, 0)), (1, (-c, -s, 0))):
            direction = matrix.TransformDir(Gf.Vec3d.Axis(axis))
            assert tuple(direction) == pytest.approx(expected, abs=5e-6)
        eye = UsdGeom.Xform(block.GetChild("Eye"))
        centre = eye.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        assert tuple(centre.ExtractTranslation()) == pytest.approx(
            (0.43 + 0.06 * c, 0.06 * s, 1.32), abs=5e-6
        )
        root.SetCustomDataByKey("pose", "aligned-320")
        block.GetAttribute("xformOp:orient").Set(orient.Get())
        assert stage.GetRootLayer().ExportToString() == aligned.read_text()

    sentinel = folder / "yaw-positive-320.usda"
    sentinel.write_text("keep")
    with pytest.raises(FileExistsError):
        build(folder, yaw=True)
    assert sentinel.read_text() == "keep"


@pytest.fixture
def turns(tmp_path: Path) -> Path:
    """Write the two relative yaw samples for independent edits."""
    from .approach import build

    folder = tmp_path / "turns"
    build(folder, yaw=True)
    return folder


@pytest.mark.parametrize("label, cap, band", [("positive", 1, 0), ("negative", 0, 1)])
def test_yaw_selects_one_lower_rivet_and_the_opposite_rear_band(
    turns: Path, label: str, cap: int, band: int
) -> None:
    from .check_approach import check
    from .check_receiver import check as seated

    pose = f"yaw-{label}-320"
    layer = turns / f"{pose}.usda"
    before = layer.read_bytes()
    with pytest.raises(ValueError, match="home or moved pose"):
        seated(layer)
    with pytest.raises(ValueError, match="Insufficient guide clearance") as error:
        check(layer)
    assert before == layer.read_bytes()
    report = str(error.value)
    assert pose in report
    # Home mm. The leading cap reaches 270 + 12 from centre. The bevels
    # leave 296 - 5 at the rear band and 240 - 20 at the casting side.
    s, c = math.sin(0.020), math.cos(0.020)
    front = 252 - 282 * s - 248 * c
    other = 252 + 258 * s - 248 * c
    rear = 252 - 291 * s - 243 * c
    end = 370 - 360 * c - 220 * s
    box = 252 - 360 * s - 240 * c
    box_end = 370 - 360 * c - 240 * s
    assert (
        f"Front: Rivet{cap}_0 {front:+.3f} mm (proxy {box:+.3f} mm) overlap" in report
    )
    assert f"Rivet{band}_0 {other:+.3f} mm clear" in report
    assert f"Rear: Band{band} {rear:+.3f} mm (proxy {box:+.3f} mm) clear" in report
    for face in ("Left", "Right"):
        assert (
            f"{face}: Casting {end:+.3f} mm (proxy {box_end:+.3f} mm) clear" in report
        )
    assert "Seat: Band0, Band1 +320.000 mm (proxy +323.000 mm) clear" in report


@pytest.mark.parametrize(
    "fault, reason",
    [
        ("sign", "Block rotation"),
        ("pivot", "Block position"),
        ("degrees", "Block rotation"),
        ("common", "Lift rotation"),
        ("double", "Block rotation"),
        ("label", "Block rotation"),
        ("names", "Rivet.*vertex"),
        ("eye", "Eye position"),
        ("proxy", "Proxy rotation"),
        ("trim", "Rivet0_1 vertex"),
        ("guide", "Rear vertex"),
        ("home", "Mark2 vertex"),
    ],
)
def test_wrong_turn_cannot_pass_as_the_expected_clash(
    turns: Path, fault: str, reason: str
) -> None:
    from pxr import Gf, Usd, UsdGeom

    from .check_approach import check

    layer = turns / "yaw-positive-320.usda"
    stage = Usd.Stage.Open(str(layer))
    root = stage.GetDefaultPrim()
    block = root.GetChild("Block")
    visual = block.GetChild("Visual")
    angle = 0.020
    match fault:
        case "sign" | "degrees":
            yaw = -angle if fault == "sign" else math.radians(angle)
            half = (math.pi / 2 + yaw) / 2
            block.GetAttribute("xformOp:orient").Set(
                Gf.Quatf(math.cos(half), 0, 0, math.sin(half))
            )
        case "pivot":
            # Turn about the home origin, moving the centre as well.
            block.GetAttribute("xformOp:translate").Set(
                (0.43 * math.cos(angle), 0.43 * math.sin(angle), 1.12)
            )
        case "common" | "double":
            target = root if fault == "common" else block
            UsdGeom.Xform(target).AddRotateZOp().Set(math.degrees(angle))
        case "label":
            root.SetCustomDataByKey("pose", "yaw-negative-320")
        case "names":
            # Swap the lower caps without changing the occupied volume.
            for i, offset in enumerate((0.54, -0.54)):
                cap = UsdGeom.Mesh(visual.GetChild(f"Rivet{i}_0"))
                cap.AddTranslateOp().Set((0, offset, 0))
        case "eye":
            block.GetChild("Eye").GetAttribute("xformOp:translate").Set(
                (-0.06 * math.sin(angle), -0.06 * math.cos(angle), 0.2)
            )
        case "proxy":
            proxy = UsdGeom.Cube(block.GetChild("Proxy"))
            translate, scale = proxy.GetOrderedXformOps()
            undo = proxy.AddRotateZOp()
            undo.Set(-math.degrees(angle))
            proxy.SetXformOpOrder([translate, undo, scale])
        case "trim":
            cap = UsdGeom.Mesh(visual.GetChild("Rivet0_1"))
            cap.AddRotateZOp().Set(-math.degrees(angle))
        case "guide":
            rear = UsdGeom.Mesh.Get(stage, "/Lift/Receiver/Rear")
            rear.AddTranslateOp().Set((0, 0.001, 0))
        case "home":
            # Both local errors are below 5 µm but home X exceeds the budget.
            mark = UsdGeom.Mesh(visual.GetChild("Mark2"))
            mark.AddTranslateOp().Set((4.98e-6, 4.98e-6, 0))

    # The live edit cannot affect a check until it reaches disk.
    with pytest.raises(ValueError, match="Front: Rivet1_0 -1.590 mm"):
        check(layer)
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError, match=reason) as error:
        check(layer)
    assert "Insufficient guide clearance" not in str(error.value)


def test_yaw_report_measures_both_caps_against_the_saved_front(turns: Path) -> None:
    from pxr import Usd, UsdGeom

    from .check_approach import check

    stage = Usd.Stage.Open(str(turns / "yaw-positive-320.usda"))
    front = UsdGeom.Mesh.Get(stage, "/Lift/Receiver/Front")
    front.AddTranslateOp().Set((0, 4e-6, 0))
    layer = turns / "edited.usda"
    stage.GetRootLayer().Export(str(layer))
    with pytest.raises(ValueError, match="Insufficient guide clearance") as error:
        check(layer)
    report = str(error.value)
    assert "Front: Rivet1_0 -1.594 mm (proxy +4.844 mm) overlap" in report
    assert "Rivet0_0 +9.205 mm clear" in report
