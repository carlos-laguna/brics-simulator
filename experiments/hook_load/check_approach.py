"""Check a saved block pose against the finite receiver guides."""

import argparse
from itertools import product
from pathlib import Path

from pxr import Gf, Sdf, Tf, Usd, UsdGeom

from .check import _require, _world
from .check_receiver import Sample, _read_sample
from .clearance import approach_gap_m, bounds, gap_state
from .fit import GAP_TOLERANCE_M, RECEIVER


def _check_layer(stage: Usd.Stage, sample: Sample) -> None:
    """Require the standalone r1 inventory, authored units and fresh extents."""
    for key in ("metersPerUnit", "kilogramsPerUnit", "upAxis"):
        _require(stage.HasAuthoredMetadata(key), f"Missing {key}")
    root = stage.GetDefaultPrim()
    _require(_world(root) == Gf.Matrix4d(1), "Lift must have identity transform")
    expected = {
        "/Lift": "Xform",
        "/Lift/Receiver": "Xform",
        "/Lift/Block": "Xform",
        "/Lift/Block/Eye": "Xform",
        "/Lift/Block/Visual": "Scope",
        "/Lift/Block/Proxy": "Cube",
    }
    for name in sample.edges_m:
        if name != "Proxy":
            parent = "Receiver" if name in RECEIVER else "Block/Visual"
            expected[f"/Lift/{parent}/{name}"] = "Mesh"
    actual = {str(p.GetPath()): p.GetTypeName() for p in stage.TraverseAll()}
    _require(actual == expected, "Unexpected approach inventory")
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if prim.IsA(UsdGeom.Mesh):
            mesh = UsdGeom.Mesh(prim)
            extent = UsdGeom.PointBased.ComputeExtent(mesh.GetPointsAttr().Get())
            _require(mesh.GetExtentAttr().Get() == extent, path + " extent")
        if prim.IsA(UsdGeom.Cube):
            _require(
                not prim.GetAttribute("extent").HasAuthoredValueOpinion(),
                path + " extent",
            )


def _report(sample: Sample) -> str:
    edges = sample.edges_m
    boxes = {
        name: bounds(p for edge in pairs for p in edge) for name, pairs in edges.items()
    }
    solids = {name: pairs for name, pairs in edges.items() if name not in RECEIVER}
    rim = boxes["Front"][1][2]

    def level(*names: str) -> str:
        bottom = min(boxes[name][0][2] for name in names)
        return f"{(bottom - rim) * 1000:+.3f} mm"

    rows = [
        f"{sample.pose} | Front rim Z {rim * 1000:.3f} mm",
        (
            f"From rim: band bottom {level('Band0', 'Band1')}, "
            f"lower rivets {level('Rivet0_0', 'Rivet1_0')}, "
            f"upper rivets {level('Rivet0_1', 'Rivet1_1')}"
        ),
    ]
    failed = False
    for face in RECEIVER:
        # A skewed box has no single inner plane at the reported coordinate.
        corners = set(product(*zip(*boxes[face], strict=True)))
        points = {p for edge in edges[face] for p in edge}
        _require(points == corners, f"{face} must be axis-aligned")
        gaps = {}
        for name, pairs in solids.items():
            gap = approach_gap_m(face, boxes[face], pairs)
            if gap is not None:
                gaps[name] = gap
        proxy = gaps.pop("Proxy", None)
        if not gaps and proxy is None and face != "Seat":
            rows.append(f"{face}: no coverage (proxy no coverage)")
            continue
        if not gaps or proxy is None:
            raise ValueError(f"{face} unsupported coverage")
        minimum = min(gaps.values())
        limiting = sorted(
            name for name, gap in gaps.items() if gap - minimum <= GAP_TOLERANCE_M
        )
        state = gap_state(minimum)
        rows.append(
            f"{face}: {', '.join(limiting)} {minimum * 1000:+.3f} mm"
            f" (proxy {proxy * 1000:+.3f} mm) {state}"
        )
        if face == "Front" and sample.pose.startswith("yaw-"):
            # Naming the minimum alone cannot show that the other cap clears.
            for name in ("Rivet0_0", "Rivet1_0"):
                if name not in limiting:
                    gap = gaps[name]
                    rows.append(
                        f"Other lower rivet at Front: {name} {gap * 1000:+.3f} mm "
                        f"{gap_state(gap)}"
                    )
        if state != "clear":
            failed = True
    report = "\n".join(rows)
    if failed:
        raise ValueError(f"Insufficient guide clearance\n{report}")
    return report


def check(source: Path) -> str:
    """Read one saved approach layer and report the limiting gaps in mm.

    Args:
        source: Standalone USDA file written by the approach example.

    Raises:
        ValueError: Invalid sample, unsupported coverage, touch or overlap.
        OSError: Cannot read the file.
        Tf.ErrorException: OpenUSD could not parse the layer.
    """
    layer = Sdf.Layer.CreateAnonymous("approach.usda")
    _require(layer.ImportFromString(source.read_bytes().decode()), "Expected USDA")
    stage = Usd.Stage.Open(layer)
    sample = _read_sample(stage, mode="approach")
    _check_layer(stage, sample)
    return _report(sample)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    try:
        print(check(parser.parse_args().source))
    except (ValueError, OSError, Tf.ErrorException) as error:
        parser.exit(1, f"{error}\n")
