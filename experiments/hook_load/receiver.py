"""Write one static fit sample with the r1 block and its own receiver."""

import argparse
from pathlib import Path

from pxr import Usd, UsdGeom, UsdPhysics

from .build import BLOCK, STEEL, _block, _box, _frame


def build(target: Path, *, moved: bool = False, obstructed: bool = False) -> None:
    """Write the seated sample as a standalone layer, without hook or sling.

    Args:
        target: New .usda file in an existing directory.
        moved: Apply a common +π/6 yaw and (0.30, −0.20, 0.10) m translation.
        obstructed: Deliberately shift the front guide 8 mm towards the rivets.

    Raises:
        ValueError: Wrong extension.
        OSError: The destination already exists or cannot be written.
    """
    if target.suffix != ".usda":
        raise ValueError("Choose a new .usda file")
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

    _block(stage)
    path = "/Lift/Receiver"
    receiver = _frame(stage, path, (0.43, 0, 0.647))
    for prim, part, instance in (
        (stage.GetPrimAtPath(BLOCK), "block.lug", "block.01"),
        (receiver.GetPrim(), "receiver.box", "bay.01"),
    ):
        prim.SetCustomDataByKey("partId", part)
        prim.SetCustomDataByKey("revision", 1)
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
    parser.add_argument("--moved", action="store_true", help="move and yaw both parts")
    parser.add_argument("--obstructed", action="store_true", help="introduce a clash")
    args = parser.parse_args()
    try:
        build(args.target, moved=args.moved, obstructed=args.obstructed)
    except (ValueError, OSError) as error:
        parser.exit(1, f"{error}\n")
