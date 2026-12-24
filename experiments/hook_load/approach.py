"""Write independent r1 block poses above a fixed receiver."""

import argparse
import math
from pathlib import Path


def build(directory: Path, *, yaw: bool = False) -> None:
    """Save static r1 placements without a hook or sling.

    Args:
        directory: New directory for standalone USDA layers.
        yaw: Write the pair at ±0.020 rad about home +Z through the block
            centre. The default writes six aligned and forward-offset poses.

    Raises:
        OSError: The directory exists or an output cannot be written.
    """
    from pxr import Gf

    from .build import BLOCK
    from .receiver import _sample

    directory.mkdir()
    stage = _sample()
    block = stage.GetPrimAtPath(BLOCK)

    def save(pose: str, height_m: float, y_m: float) -> None:
        stage.GetDefaultPrim().SetCustomDataByKey("pose", pose)
        block.GetAttribute("xformOp:translate").Set((0.43, y_m, 0.80 + height_m))
        with (directory / f"{pose}.usda").open("x", encoding="utf-8") as stream:
            stream.write(stage.GetRootLayer().ExportToString())

    if yaw:
        for label, angle_rad in (("positive", 0.020), ("negative", -0.020)):
            half = (math.pi / 2 + angle_rad) / 2
            block.GetAttribute("xformOp:orient").Set(
                Gf.Quatf(math.cos(half), 0, 0, math.sin(half))
            )
            save(f"yaw-{label}-320", 0.320, 0)
        return

    for height_m in (0.500, 0.400, 0.320):
        for placement, y_m in (("aligned", 0), ("offset", -0.008)):
            save(f"{placement}-{height_m * 1000:.0f}", height_m, y_m)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument(
        "--yaw", action="store_true", help="write two opposite block turns at 320 mm"
    )
    args = parser.parse_args()
    try:
        build(args.directory, yaw=args.yaw)
    except OSError as error:
        parser.exit(1, f"{error}\n")
