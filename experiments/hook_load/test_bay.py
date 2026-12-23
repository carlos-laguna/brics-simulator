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


@pytest.fixture
def bay(tmp_path: Path) -> Path:
    from .bay import write_layer

    source = tmp_path / "bay.usda"
    write_layer(source)
    return source


def test_check_measures_the_lowest_band_above_the_highest_guide(bay: Path) -> None:
    from .check_bay import measure

    result = measure(bay)
    assert result.load_bottom_m == pytest.approx(0.647, abs=5e-6)
    assert result.guide_top_m == pytest.approx(0.567, abs=5e-6)
    assert result.gap_m == pytest.approx(0.080, abs=10e-6)


@pytest.mark.parametrize(
    "fault, reason",
    [
        ("stale", "Receiver position"),
        ("twice", "Receiver position"),
        ("mount", "Support body0 world local"),
        ("empty", "Support body0"),
        ("pin", "Sling body1 Eye local"),
        ("world", "Sling body1.*Block"),
        ("missing", "Sling body1.*Block"),
        ("unlimited", "Sling maximum"),
        ("included", "Sling exclusion"),
        ("swapped", "Receiver partId"),
        ("revision", "Block revision"),
        ("instance", "Hook instanceId"),
        ("extent", "Post extent"),
        ("inside", "Front vertex"),
        ("post", "Post vertex"),
        ("hidden", "Beam hidden"),
        ("duplicate", "meshes"),
        ("reset", "Block detached"),
        ("floor", "Floor position"),
        ("scale", "metersPerUnit"),
        ("unit", "kilogramsPerUnit"),
        ("trim", "mass properties"),
        ("inertia", "Block inertia"),
        ("extra", "collision proxies"),
        ("proxy", "Proxy vertex"),
        ("proxy-extent", "Proxy extent"),
        ("instancer", "PointInstancer"),
        ("line", "Line end plane"),
        ("twist", "Line ring"),
        ("indices", "Line side"),
        ("collision", "Sling collision"),
        ("cap", "Cap ring"),
        ("blocked", "Sling body1 Eye local"),
        ("pose", "suspended pose"),
        ("time", "static pose"),
    ],
)
def test_bad_bay_cannot_report_clearance(bay: Path, fault: str, reason: str) -> None:
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics

    from .check_bay import measure

    stage = Usd.Stage.Open(str(bay))
    receiver = stage.GetPrimAtPath("/Lift/Receiver")
    block = stage.GetPrimAtPath("/Lift/Block")
    sling = stage.GetPrimAtPath("/Lift/Sling")
    support = stage.GetPrimAtPath("/Lift/Rig/Support")
    post = UsdGeom.Mesh.Get(stage, "/Lift/Frame/Post")
    match fault:
        case "stale" | "twice":
            z = 0.647 if fault == "stale" else -0.353
            receiver.GetAttribute("xformOp:translate").Set((0.43, 0, z))
        case "mount":
            support.GetAttribute("physics:localPos0").Set((0, 0, 0.18))
        case "empty":
            support.GetRelationship("physics:body0").SetTargets([])
        case "pin":
            # Transverse 1 mm slip changes the length by only 0.67 µm.
            sling.GetAttribute("physics:localPos1").Set((0.001, -0.06, 0.20))
        case "world" | "missing":
            targets = [] if fault == "world" else ["/Lift/Missing"]
            sling.GetRelationship("physics:body1").SetTargets(targets)
        case "unlimited":
            sling.GetAttribute("physics:maxDistance").Set(-1)
        case "included":
            sling.GetAttribute("physics:excludeFromArticulation").Set(False)
        case "swapped":
            receiver.SetCustomDataByKey("partId", "block.lug")
        case "revision":
            block.SetCustomDataByKey("revision", True)
        case "instance":
            stage.GetPrimAtPath("/Lift/Rig/Hook").SetCustomDataByKey(
                "instanceId", "block.01"
            )
        case "extent":
            post.GetExtentAttr().Set([(0, 0, 0), (1, 1, 1)])
        case "inside":
            # An inward dent leaves all bounds and the front elevation intact.
            attr = receiver.GetChild("Front").GetAttribute("points")
            points = attr.Get()
            points[2] += (0, -0.005, 0)
            attr.Set(points)
        case "post":
            post.AddTranslateOp().Set((0.4, 0, 0))
        case "hidden":
            UsdGeom.Mesh.Get(stage, "/Lift/Frame/Beam").MakeInvisible()
        case "duplicate":
            root = stage.GetRootLayer()
            assert Sdf.CopySpec(
                root, "/Lift/Block/Visual/Casting", root, "/Lift/SecondBlock"
            )
        case "reset":
            UsdGeom.Xform(block).SetResetXformStack(True)
        case "floor":
            stage.GetPrimAtPath("/Lift/Floor").GetAttribute("xformOp:translate").Set(
                (0.2, 0, 0.14)
            )
        case "scale":
            UsdGeom.SetStageMetersPerUnit(stage, 0.001)
        case "unit":
            stage.ClearMetadata("kilogramsPerUnit")
        case "trim":
            UsdPhysics.MassAPI.Apply(block.GetChild("Visual").GetChild("Plate"))
        case "inertia":
            block.GetAttribute("physics:diagonalInertia").Set(
                (0.6084, 0.336016, 0.764416)
            )
        case "proxy":
            # Two small local errors put a world corner 6 µm out.
            cube = block.GetChild("Proxy")
            cube.GetAttribute("xformOp:translate").Set((4e-6, 0, 0))
            cube.GetAttribute("xformOp:scale").Set((0.480004, 0.72, 0.30))
        case "proxy-extent":
            cube = UsdGeom.Cube(block.GetChild("Proxy"))
            cube.CreateExtentAttr([(-1, -1, -1), (1, 1, 1)])
        case "instancer":
            UsdGeom.PointInstancer.Define(stage, "/Lift/More")
        case "blocked":
            sling.GetAttribute("physics:localPos1").Block()
        case "collision":
            sling.GetAttribute("physics:collisionEnabled").Block()
        case "indices":
            # The same half turn can be hidden in the face connectivity.
            attr = stage.GetPrimAtPath("/Lift/Visual/Line").GetAttribute(
                "faceVertexIndices"
            )
            attr.Set([i if i < 32 else 32 + (i - 32 + 16) % 32 for i in attr.Get()])
        case "cap" | "twist":
            # The bottom cap ring still spans the original extent even
            # when the entire top ring misses Mount. A half turn of just
            # one sling ring preserves both ends but collapses the middle.
            path = "Rig/Hook/Visual/Cap" if fault == "cap" else "Visual/Line"
            mesh = UsdGeom.Mesh.Get(stage, "/Lift/" + path)
            attr = mesh.GetPointsAttr()
            points = attr.Get()
            ring = list(points)[32:]
            for i, (x, y, z) in enumerate(ring):
                points[i + 32] = (
                    (0.04 + x / 10, y / 10, z)
                    if fault == "cap"
                    else ring[(i + 16) % 32]
                )
            attr.Set(points)
            mesh.GetExtentAttr().Set(UsdGeom.PointBased.ComputeExtent(points))
        case "line":
            # Opposite points keep their mean and radius, but leave the pin plane.
            line = UsdGeom.Mesh.Get(stage, "/Lift/Visual/Line")
            points = line.GetPointsAttr().Get()
            points[0] = (0.0472, 0, 1.5904)
            points[16] = (0.0328, 0, 1.6096)
            line.GetPointsAttr().Set(points)
            line.GetExtentAttr().Set(UsdGeom.PointBased.ComputeExtent(points))
        case "pose":
            stage.GetDefaultPrim().SetCustomDataByKey("pose", "home")
        case "time":
            sling.GetAttribute("physics:maxDistance").Set(-1, 1)
        case "extra":
            UsdPhysics.CollisionAPI.Apply(post.GetPrim())

    edited = bay.with_name("edited.usda")
    assert stage.GetRootLayer().Export(str(edited))
    original = edited.read_bytes()
    with pytest.raises(ValueError, match=reason):
        measure(edited)
    assert edited.read_bytes() == original


def test_check_command_reads_saved_bytes_and_reports_only_valid_levels(
    bay: Path,
) -> None:
    import subprocess
    import sys

    from pxr import Usd, UsdGeom

    def run() -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [sys.executable, "-O", "-m", "experiments.hook_load.check_bay", str(bay)],
            check=False,
            capture_output=True,
            text=True,
        )

    stage = Usd.Stage.Open(str(bay))
    front = UsdGeom.Mesh.Get(stage, "/Lift/Receiver/Front")
    front.AddTranslateOp().Set((0, 0, 3e-6))
    original = run()
    assert original.returncode == 0 and "80.000 mm" in original.stdout
    assert "omitted Hook" in original.stdout
    stage.GetRootLayer().Save()
    shifted = run()
    assert shifted.returncode == 0 and "79.997 mm" in shifted.stdout
    stage.GetPrimAtPath("/Lift/Sling").GetAttribute("physics:maxDistance").Set(-1)
    stage.GetRootLayer().Save()
    data = bay.read_bytes()
    bad = run()
    assert bad.returncode == 1 and "Sling maximum" in bad.stderr
    assert not bad.stdout and "Traceback" not in bad.stderr
    assert bay.read_bytes() == data


def test_bay_command_draws_the_checked_layer_in_a_new_directory(tmp_path: Path) -> None:
    import hashlib
    import subprocess
    import sys
    from xml.etree import ElementTree

    folder = tmp_path / "sample"
    command = [sys.executable, "-m", "experiments.hook_load.bay", str(folder)]
    subprocess.run(command, check=True)
    assert {p.name for p in folder.iterdir()} == {"bay.usda", "bay.svg"}
    layer = (folder / "bay.usda").read_bytes()
    drawing = (folder / "bay.svg").read_bytes()
    svg = ElementTree.fromstring(drawing)
    assert hashlib.sha256(layer).hexdigest() in svg.findtext("{*}desc", "")
    assert "suspended" in svg.findtext("{*}title", "")
    assert "80.000 mm" in " ".join(svg.itertext())
    failed = subprocess.run(command, check=False, capture_output=True, text=True)
    assert failed.returncode == 1 and "File exists" in failed.stderr
    assert (folder / "bay.usda").read_bytes() == layer
    assert (folder / "bay.svg").read_bytes() == drawing


def test_elevation_projects_the_measured_faces_and_pin_centres(bay: Path) -> None:
    from xml.etree import ElementTree

    from .elevation import write

    target = bay.with_suffix(".svg")
    write(bay, target)
    svg = ElementTree.parse(target).getroot()
    view = svg.find("{*}g[@id='elevation']")
    assert view is not None and view.get("transform") == "translate(283 916) scale(.36)"
    assert len(view.findall("{*}g")) == 37

    order = [part.get("id") for part in view.findall("{*}g")]
    assert order.index("Receiver-Rear") < order.index("Receiver-Front")
    ruler = svg.find("{*}line[@id='scale']")
    assert ruler is not None
    assert float(ruler.attrib["y2"]) - float(ruler.attrib["y1"]) == pytest.approx(180)

    def limits(name: str) -> tuple[float, float, float, float]:
        points = [
            tuple(map(float, xy.split(",")))
            for face in view.findall(f"{{*}}g[@id='{name}']/{{*}}polygon")
            for xy in face.attrib["points"].split()
        ]
        x, y = zip(*points)
        return min(x), max(x), min(y), max(y)

    for name, bounds in (
        ("Block-Casting", (70, 790, -950, -650)),
        ("Block-Band1", (134, 186, -953, -647)),
        ("Receiver-Front", (60, 800, -567, -147)),
        ("Frame-Step0", (-450, -390, -227, -127)),
        ("Frame-Beam", (-500, 240, -2100, -1980)),
        ("Hook-Bow", (-140, 220, -1905, -1560)),
        ("Floor-Slab", (-600, 1000, -127, -77)),
    ):
        assert limits(name) == pytest.approx(bounds, abs=0.005)
    for name, x, y in (("Mount", 0, -1980), ("Seat", 40, -1600), ("Eye", 490, -1000)):
        mark = view.find(f"{{*}}circle[@id='{name}']")
        assert mark is not None
        assert float(mark.attrib["cx"]) == pytest.approx(x, abs=0.005)
        assert float(mark.attrib["cy"]) == pytest.approx(y, abs=0.005)


def test_view_uses_saved_guide_and_preserves_files_on_failure(bay: Path) -> None:
    from pxr import Usd, UsdGeom

    from .elevation import write

    stage = Usd.Stage.Open(str(bay))
    front = UsdGeom.Mesh.Get(stage, "/Lift/Receiver/Front")
    shift = front.AddTranslateOp()
    shift.Set((0, 0, 3e-6))
    first = bay.with_suffix(".svg")
    write(bay, first)
    original = first.read_bytes()
    assert b"80.000 mm" in original
    stage.GetRootLayer().Save()
    second = bay.with_name("shifted.svg")
    write(bay, second)
    assert "79.997 mm" in second.read_text()
    with pytest.raises(FileExistsError):
        write(bay, first)
    shift.Set((0, 0.008, 0))
    stage.GetRootLayer().Save()
    edited = bay.read_bytes()
    bad = bay.with_name("bad.svg")
    with pytest.raises(ValueError, match="Front vertex"):
        write(bay, bad)
    assert not bad.exists() and first.read_bytes() == original
    assert bay.read_bytes() == edited
