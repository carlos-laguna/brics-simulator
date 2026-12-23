"""Assemble the inclined suspension above a matching static receiver."""

from pathlib import Path


def write_layer(target: Path) -> None:
    """Write a standalone bay at the suspended pose, with visual context only.

    Args:
        target: New .usda path in an existing directory.

    Raises:
        ValueError: The extension is not .usda.
        OSError: The destination exists or cannot be written.
    """
    from .build import AMBER, BLOCK, HOOK, PALE, STEEL, _box, _frame, _suspension
    from .receiver import _identify, _receiver

    if target.suffix != ".usda":
        raise ValueError("Choose a new .usda file")
    stage = _suspension()
    root = stage.GetDefaultPrim()
    _identify(root, "brics.placement.bay", "placement.01")
    root.SetCustomDataByKey("pose", "suspended")
    _identify(stage.GetPrimAtPath(HOOK), "hook.pin", "hook.01")
    _identify(stage.GetPrimAtPath(BLOCK), "block.lug", "block.01")
    _identify(stage.GetPrimAtPath("/Lift/Sling"), "sling.single", "line.01")

    # Lower the complete receiver, leaving the world anchor and both pins fixed.
    seat_z = 0.647 - 0.500
    _receiver(stage, (0.43, 0, seat_z))
    floor_z = seat_z - 0.020
    floor = _frame(stage, "/Lift/Floor", (0.20, 0, floor_z))
    _identify(floor.GetPrim(), "floor.slab", "floor.01")
    _box(stage, "/Lift/Floor/Slab", (0, 0, -0.025), (1.60, 1, 0.050), PALE)

    path = "/Lift/Frame"
    frame = _frame(stage, path, (-0.420, 0, floor_z))
    _identify(frame.GetPrim(), "frame.post", "frame.01")
    height = 1.98 - floor_z
    _box(stage, path + "/Post", (0, 0, height / 2), (0.16, 0.20, height), STEEL)
    _box(stage, path + "/Beam", (0.29, 0, height + 0.06), (0.74, 0.20, 0.12), STEEL)
    for i in range(5):
        centre = (0, -0.101, (i + 0.5) * 0.10)
        _box(
            stage,
            f"{path}/Step{i}",
            centre,
            (0.06, 0.002, 0.10),
            AMBER if i % 2 else PALE,
        )

    with target.open("x", encoding="utf-8") as stream:
        stream.write(stage.GetRootLayer().ExportToString())


def build(directory: Path) -> None:
    """Create a new directory with the layer and its checked elevation.

    Args:
        directory: New path under an existing parent. Existing paths are refused.

    Raises:
        OSError: Cannot create the directory or write the files.
        ValueError: The saved geometry fails the static checks.
        Tf.ErrorException: OpenUSD could not compose the layer.
    """
    from .elevation import write

    directory.mkdir()
    source = directory / "bay.usda"
    write_layer(source)
    write(source, directory / "bay.svg")


if __name__ == "__main__":
    import argparse

    from pxr import Tf

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "directory", type=Path, help="new folder for bay.usda and bay.svg"
    )
    try:
        build(parser.parse_args().directory)
    except (ValueError, OSError, Tf.ErrorException) as error:
        parser.exit(1, f"{error}\n")
