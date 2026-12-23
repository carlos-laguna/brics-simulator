"""Write six independent r1 block poses above a fixed receiver."""

import argparse
from pathlib import Path


def build(directory: Path) -> None:
    """Save aligned and forward-offset samples without a hook or sling.

    Args:
        directory: New directory for the six standalone USDA layers.

    Raises:
        OSError: The directory exists or an output cannot be written.
    """
    from .build import BLOCK
    from .receiver import _sample

    directory.mkdir()
    stage = _sample()
    centre = stage.GetPrimAtPath(BLOCK).GetAttribute("xformOp:translate")
    for height_m in (0.500, 0.400, 0.320):
        for placement, y_m in (("aligned", 0), ("offset", -0.008)):
            pose = f"{placement}-{height_m * 1000:.0f}"
            stage.GetDefaultPrim().SetCustomDataByKey("pose", pose)
            centre.Set((0.43, y_m, 0.80 + height_m))
            with (directory / f"{pose}.usda").open("x", encoding="utf-8") as stream:
                stream.write(stage.GetRootLayer().ExportToString())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    try:
        build(parser.parse_args().directory)
    except OSError as error:
        parser.exit(1, f"{error}\n")
