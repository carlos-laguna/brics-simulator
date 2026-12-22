"""Write one static fit sample with a choice of two casting depths."""

import argparse
from pathlib import Path

from pxr import Usd, UsdGeom, UsdPhysics

from .build import BLOCK, R1_DEPTH_M, STEEL, _block, _box, _frame

_REVISIONS = {R1_DEPTH_M: 1, 0.496: 2}


def build(
    target: Path,
    *,
    depth_m: float = R1_DEPTH_M,
    moved: bool = False,
    obstructed: bool = False,
) -> None:
    """Write the seated sample as a standalone layer, without hook or sling.

    Args:
        target: New .usda file in an existing directory.
        depth_m: Casting depth along local X, 0.480 or 0.496 m.
        moved: Apply a common +π/6 yaw and (0.30, −0.20, 0.10) m translation.
        obstructed: For r1 only, shift the front guide 8 mm towards the rivets.

    Raises:
        ValueError: Wrong extension, unsupported depth or shifted guide with r2.
        OSError: The destination already exists or cannot be written.
    """
    if target.suffix != ".usda":
        raise ValueError("Choose a new .usda file")
    if depth_m not in _REVISIONS:
        raise ValueError("Choose a casting depth of 0.480 or 0.496 m")
    revision = _REVISIONS[depth_m]
    if obstructed and revision != 1:
        raise ValueError("--obstructed requires the 0.480 m block")
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    root = UsdGeom.Xform.Define(stage, "/Lift")
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetCustomDataByKey("pose", "moved" if moved else "home")
    if moved:
        root.AddTranslateOp().Set((0.30, -0.20, 0.10))
        root.AddRotateZOp().Set(30)  # USD rotation ops use degrees.

    _block(stage, depth_m)
    path = "/Lift/Receiver"
    receiver = _frame(stage, path, (0.43, 0, 0.647))
    for prim, part, instance, version in (
        (stage.GetPrimAtPath(BLOCK), "block.lug", "block.01", revision),
        (receiver.GetPrim(), "receiver.box", "bay.01", 1),
    ):
        prim.SetCustomDataByKey("partId", part)
        prim.SetCustomDataByKey("revision", version)
        prim.SetCustomDataByKey("instanceId", instance)

    # Local origin at the seat centre. Each guide stands on its top face.
    guide = (0.60, 0.24, 0.075)
    _box(stage, path + "/Seat", (0, 0, -0.010), (0.780, 0.544, 0.020), STEEL)
    for name, x in (("Left", -0.380), ("Right", 0.380)):
        _box(stage, f"{path}/{name}", (x, 0, 0.210), (0.020, 0.544, 0.420), guide)
    front = -0.262 + (0.008 if obstructed else 0)
    for name, y in (("Front", front), ("Rear", 0.262)):
        _box(stage, f"{path}/{name}", (0, y, 0.210), (0.740, 0.020, 0.420), guide)

    with target.open("x", encoding="utf-8") as stream:
        stream.write(stage.GetRootLayer().ExportToString())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", type=Path)
    parser.add_argument(
        "--depth-m",
        type=float,
        choices=_REVISIONS,
        default=R1_DEPTH_M,
        help="casting depth in metres (default 0.480)",
    )
    parser.add_argument("--moved", action="store_true", help="move and yaw both parts")
    parser.add_argument(
        "--obstructed", action="store_true", help="shift the r1 front guide"
    )
    args = parser.parse_args()
    try:
        build(
            args.target,
            depth_m=args.depth_m,
            moved=args.moved,
            obstructed=args.obstructed,
        )
    except (ValueError, OSError) as error:
        parser.exit(1, f"{error}\n")
