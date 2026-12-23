"""Add a preview finish to the casting in a saved receiver sample."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pxr import Usd

_CASTING = "/Lift/Block/Visual/Casting"
_PAINT = "/Lift/Paint"
_SURFACE = _PAINT + "/Surface"
_TEAL = (0.025, 0.335, 0.395)


def _saved(path: Path) -> Usd.Stage:
    """Read from disk even when a live stage has unsaved edits."""
    from pxr import Sdf, Usd

    if path.suffix != ".usda":
        raise ValueError("Expected a .usda file")
    layer = Sdf.Layer.OpenAsAnonymous(str(path))
    if not layer:
        raise ValueError(f"Cannot open {path}")
    return Usd.Stage.Open(layer)


def _paint(source: Path, roughness: float) -> str:
    from pxr import Gf, Sdf, UsdPhysics, UsdShade

    from .check_receiver import read_sample

    if roughness not in (0.25, 0.75):
        raise ValueError("Choose roughness 0.25 or 0.75")
    stage = _saved(source)
    read_sample(stage)
    for prim in stage.TraverseAll():
        if (
            prim.GetPath() == _PAINT
            or prim.IsA(UsdShade.Material)
            or prim.IsA(UsdShade.Shader)
            or prim.HasAPI(UsdPhysics.MaterialAPI)
            or prim.HasAPI(UsdShade.MaterialBindingAPI)
            or any(
                n.startswith("material:binding")
                for n in prim.GetAuthoredPropertyNames()
            )
        ):
            raise ValueError(f"Expected an unpainted receiver, check {prim.GetPath()}")

    material = UsdShade.Material.Define(stage, _PAINT)
    shader = UsdShade.Shader.Define(stage, _SURFACE)
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*_TEAL))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    output = shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput().ConnectToSource(output)
    api = UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(_CASTING))
    api.Bind(material, materialPurpose=UsdShade.Tokens.preview)
    return str(stage.GetRootLayer().ExportToString())


def write(source: Path, target: Path, *, roughness: float) -> None:
    """Write a copy with a synthetic finish on the casting alone.

    Args:
        source: Unpainted receiver USDA at either depth and pose.
        target: New .usda path in an existing directory.
        roughness: Dimensionless preview roughness, 0.25 or 0.75.

    Raises:
        ValueError: Invalid design, finish or format.
        OSError: The destination exists or cannot be written.
        Tf.ErrorException: OpenUSD could not read or edit the sample.
    """
    if target.suffix != ".usda":
        raise ValueError("Choose a new .usda file")
    data = _paint(source, roughness)
    with target.open("x", encoding="utf-8") as stream:
        stream.write(data)
