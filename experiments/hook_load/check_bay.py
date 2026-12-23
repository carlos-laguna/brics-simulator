"""Check the saved static bay and measure vertical separation in world axes."""

import argparse
import hashlib
import math
from dataclasses import dataclass
from itertools import pairwise, product
from pathlib import Path

from pxr import Gf, Sdf, Tf, Usd, UsdGeom

from .check import SLING, SUPPORT, _check_suspension, _require, _transform, _world
from .check_receiver import _bounds, _check_solid, _check_vertices
from .fit import GAP_TOLERANCE_M, RECEIVER, Bounds, block_design
from .reference import BLOCK, CYLINDERS, HOOK, MOUNT, Vec3, check_values

_RECEIVER = "/Lift/Receiver"
_FRAME = "/Lift/Frame"
_FLOOR = "/Lift/Floor"

# Independent world elevations in metres, including the five ruler divisions.
_CONTEXT: dict[str, Bounds] = {
    _FLOOR + "/Slab": ((-0.60, -0.50, 0.077), (1.00, 0.50, 0.127)),
    _FRAME + "/Post": ((-0.50, -0.10, 0.127), (-0.34, 0.10, 1.980)),
    _FRAME + "/Beam": ((-0.50, -0.10, 1.980), (0.24, 0.10, 2.100)),
    **{
        f"{_FRAME}/Step{i}": ((-0.45, -0.102, z), (-0.39, -0.10, z + 0.100))
        for i, z in enumerate((0.127, 0.227, 0.327, 0.427, 0.527))
    },
}


@dataclass(frozen=True)
class Bay:
    """Saved digest, world Z levels and fresh copies of world geometry in metres."""

    sha256: str
    load_bottom_m: float
    guide_top_m: float
    faces_m: dict[str, list[list[Vec3]]]
    landmarks_m: dict[str, Vec3]
    opening_m: tuple[float, float]

    @property
    def gap_m(self) -> float:
        """Return the height of the lowest load point above the highest guide."""
        return self.load_bottom_m - self.guide_top_m


def _frames(stage: Usd.Stage) -> None:
    for key in ("metersPerUnit", "kilogramsPerUnit"):
        _require(stage.HasAuthoredMetadata(key) and stage.GetMetadata(key) == 1, key)
    for prim in stage.Traverse():
        _require(
            not prim.IsInstance() and not prim.IsA(UsdGeom.PointInstancer),
            f"Unexpected instance or PointInstancer at {prim.GetPath()}",
        )
        node = UsdGeom.Xformable(prim)
        _require(
            not node or not node.GetResetXformStack(), f"{prim.GetPath()} detached"
        )
    support = stage.GetPrimAtPath(SUPPORT)
    _require(
        "physics:body0" not in support.GetAuthoredPropertyNames(),
        "Support body0 must be absent",
    )
    _require(
        stage.GetDefaultPrim().GetCustomDataByKey("pose") == "suspended",
        "Expected suspended pose",
    )
    for path, part, instance in (
        ("/Lift", "brics.placement.bay", "placement.01"),
        (HOOK, "hook.pin", "hook.01"),
        (SLING, "sling.single", "line.01"),
        (BLOCK, "block.lug", "block.01"),
        (_RECEIVER, "receiver.box", "bay.01"),
        (_FRAME, "frame.post", "frame.01"),
        (_FLOOR, "floor.slab", "floor.01"),
    ):
        prim = stage.GetPrimAtPath(path)
        for key, value in (("partId", part), ("instanceId", instance), ("revision", 1)):
            actual = prim.GetCustomDataByKey(key)
            _require(type(actual) is type(value) and actual == value, f"{path} {key}")
    for path, position in (
        (_RECEIVER, (0.43, 0, 0.147)),
        (_FRAME, (-0.42, 0, 0.127)),
        (_FLOOR, (0.20, 0, 0.127)),
    ):
        node = UsdGeom.Xform.Get(stage, path)
        _require(bool(node), f"Expected Xform at {path}")
        _transform(path, node.GetLocalTransformation(), position)
        _transform(path, _world(node.GetPrim()), position)


def _shaft(path: str, points: list[Gf.Vec3d], faces: list[list[int]]) -> None:
    """Require matching regular end rings, including the cap at Mount."""
    end: Vec3
    if path == HOOK + "/Visual/Cap":
        start, end, radius = (0.0, 0.0, 1.958), MOUNT, 0.054
    else:
        start, end, radius = CYLINDERS[path]
    _require(len(points) == 64, path + " ring count")
    # Check the edges that actually join the two rings. Relabelling
    # one end in the index buffer alone can also collapse the shaft.
    sides = {
        (a, b) for face in faces for a, b in pairwise(face + face[:1]) if a < 32 <= b
    }
    _require(sides == {(i, i + 32) for i in range(32)}, path + " side edges")
    axis = (Gf.Vec3d(*end) - Gf.Vec3d(*start)).GetNormalized()
    # Phase may vary, but corresponding vertices must have the same
    # radial offset at both ends. A twisted shaft can pass both bounds.
    u = points[0] - Gf.Vec3d(*start)
    check_values(path + " end plane", (Gf.Dot(u, axis),), (0,))
    check_values(path + " radius", (u.GetLength(),), (radius,))
    v = Gf.Cross(axis, u)
    for i, point in enumerate(points):
        centre = Gf.Vec3d(*(start if i < 32 else end))
        angle = math.tau * (i % 32) / 32
        expected = centre + math.cos(angle) * u + math.sin(angle) * v
        check_values(path + " ring", tuple(point), tuple(expected))


def _proxy(stage: Usd.Stage, path: str, design: Bounds) -> Bounds:
    """Check actual world corners as well as the local box and its owner."""
    cube = UsdGeom.Cube.Get(stage, path + "/Proxy")
    _require(not cube.GetExtentAttr().HasAuthoredValueOpinion(), path + "/Proxy extent")
    matrix = _world(cube.GetPrim())
    half = cube.GetSizeAttr().Get() / 2
    corners = [matrix.Transform(Gf.Vec3d(*p)) for p in product((-half, half), repeat=3)]
    _check_vertices("Proxy", corners, design)
    return _bounds(corners)


def _interfaces(boxes: dict[str, Bounds]) -> None:
    """Check intended contacts and reject penetration of the added context."""
    post = boxes[_FRAME + "/Post"]
    beam = boxes[_FRAME + "/Beam"]
    floor = boxes[_FLOOR + "/Slab"]
    seat = boxes[_RECEIVER + "/Seat"]
    cap = boxes[HOOK + "/Visual/Cap"]
    for lower, upper in ((post, beam), (cap, beam), (floor, post), (floor, seat)):
        _require(abs(lower[1][2] - upper[0][2]) <= GAP_TOLERANCE_M, "Fixture contact")
    # An overlap of the boxes on all three axes is sufficient to reject
    # this layout. Do not apply that rule within the detailed suspension.
    for path in _CONTEXT:
        lo, hi = boxes[path]
        for other, (a, b) in boxes.items():
            if path != other:
                depth = min(min(hi[i], b[i]) - max(lo[i], a[i]) for i in range(3))
                _require(depth <= GAP_TOLERANCE_M, f"{path} overlaps {other}")


def _levels(boxes: dict[str, Bounds]) -> tuple[float, float]:
    """Require the whole projected load inside the opening before comparing Z."""
    receiver = {name: boxes[f"{_RECEIVER}/{name}"] for name in RECEIVER}
    load = [box for path, box in boxes.items() if path.startswith(BLOCK + "/")]
    left = receiver["Left"][1][0]
    right = receiver["Right"][0][0]
    front = receiver["Front"][1][1]
    rear = receiver["Rear"][0][1]
    for lo, hi in load:
        margins = lo[0] - left, right - hi[0], lo[1] - front, rear - hi[1]
        _require(min(margins) > GAP_TOLERANCE_M, "Load outside opening")
    bottom = min(lo[2] for lo, _ in load)
    top = max(hi[2] for name, (_, hi) in receiver.items() if name != "Seat")
    check_values("Load and guide levels", (bottom, top), (0.647, 0.567))
    _require(abs(bottom - top - 0.080) <= GAP_TOLERANCE_M, "Wrong vertical gap")
    return bottom, top


def measure(source: Path) -> Bay:
    """Reopen the actual saved bay and check its suspended pose.

    Args:
        source: Standalone .usda from the bay example.

    Raises:
        ValueError: Invalid design, placement or geometry.
        OSError: The file could not be read.
        Tf.ErrorException: OpenUSD could not parse or compose the layer.
    """
    if source.suffix != ".usda":
        raise ValueError("Expected a bay .usda")
    data = source.read_bytes()
    layer = Sdf.Layer.CreateAnonymous("bay.usda")
    _require(layer.ImportFromString(data.decode("utf-8")), "Expected a bay USDA")
    stage = Usd.Stage.Open(layer)
    boxes = _CONTEXT.copy()
    for name, ((x, y, z), (u, v, w)) in RECEIVER.items():
        boxes[f"{_RECEIVER}/{name}"] = (x, y, z - 0.5), (u, v, w - 0.5)
    vertices = _check_suspension(stage, set(boxes))
    _frames(stage)
    _, block = block_design(1)
    boxes.update({f"{BLOCK}/Visual/{name}": bounds for name, bounds in block.items()})
    faces: dict[str, list[list[Vec3]]] = {}
    for path, points in vertices.items():
        mesh = UsdGeom.Mesh.Get(stage, path)
        extent = mesh.GetExtentAttr().Get()
        computed = UsdGeom.PointBased.ComputeExtent(mesh.GetPointsAttr().Get())
        _require(extent == computed, path + " extent")
        indices = iter(mesh.GetFaceVertexIndicesAttr().Get())
        polygons = [
            [next(indices) for _ in range(count)]
            for count in mesh.GetFaceVertexCountsAttr().Get()
        ]
        if path in CYLINDERS or path == HOOK + "/Visual/Cap":
            _shaft(path, points, polygons)
        if path in boxes:
            _check_solid(mesh, points, boxes[path])
        faces[path] = [[tuple(points[i]) for i in face] for face in polygons]

    measured = {path: _bounds(points) for path, points in vertices.items()}
    measured[BLOCK + "/Proxy"] = _proxy(stage, BLOCK, block["Casting"])
    measured[HOOK + "/Proxy"] = _proxy(
        stage, HOOK, ((-0.14, -0.06, 1.56), (0.22, 0.06, 1.98))
    )
    _interfaces(measured)
    bottom, top = _levels(measured)
    landmarks = {}
    for owner, name in ((HOOK, "Mount"), (HOOK, "Seat"), (BLOCK, "Eye")):
        matrix = _world(stage.GetPrimAtPath(f"{owner}/{name}"))
        landmarks[name] = tuple(matrix.ExtractTranslation())
    opening = (
        measured[_RECEIVER + "/Right"][0][0] - measured[_RECEIVER + "/Left"][1][0],
        measured[_RECEIVER + "/Rear"][0][1] - measured[_RECEIVER + "/Front"][1][1],
    )
    return Bay(hashlib.sha256(data).hexdigest(), bottom, top, faces, landmarks, opening)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    try:
        bay = measure(parser.parse_args().source)
    except (ValueError, OSError, Tf.ErrorException) as error:
        parser.exit(1, f"{error}\n")
    print(
        f"Load bottom Z {bay.load_bottom_m * 1000:.3f} mm, "
        f"guide top Z {bay.guide_top_m * 1000:.3f} mm, "
        f"vertical gap {bay.gap_m * 1000:.3f} mm"
    )
    print("Static only. OpenUSD 26.5 omitted Hook from the aggregate articulation.")
