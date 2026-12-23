"""Apply or check a preview finish on the casting in a saved receiver sample."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pxr import Usd

_CASTING = "/Lift/Block/Visual/Casting"
_PAINT = "/Lift/Paint"
_SURFACE = _PAINT + "/Surface"
_TEAL = (0.025, 0.335, 0.395)
_ROUGHNESS = (0.25, 0.75)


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

    if roughness not in _ROUGHNESS:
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
    _verify_surface(stage, roughness)
    return str(stage.GetRootLayer().ExportToString())


def _verify_surface(stage: Usd.Stage, roughness: float) -> None:
    """Resolve the binding and its shader on the composed sample."""
    from pxr import Gf, Sdf, UsdShade

    casting = stage.GetPrimAtPath(_CASTING)
    if not casting or not casting.HasAPI(UsdShade.MaterialBindingAPI):
        raise ValueError("Missing casting preview binding")
    api = UsdShade.MaterialBindingAPI(casting)
    material, binding = api.ComputeBoundMaterial(UsdShade.Tokens.preview)
    if (
        not material
        or material.GetPath() != _PAINT
        or binding.GetPath() != _CASTING + ".material:binding:preview"
    ):
        raise ValueError("Unexpected casting preview binding")

    shader, name, kind = material.ComputeSurfaceSource()
    if (
        not shader
        or shader.GetPath() != _SURFACE
        or shader.GetIdAttr().Get() != "UsdPreviewSurface"
        or name != "surface"
        or kind != UsdShade.AttributeType.Output
    ):
        raise ValueError("Expected the UsdPreviewSurface surface output")
    for key, data_type, value in (
        ("diffuseColor", Sdf.ValueTypeNames.Color3f, Gf.Vec3f(*_TEAL)),
        ("metallic", Sdf.ValueTypeNames.Float, 0),
        ("roughness", Sdf.ValueTypeNames.Float, roughness),
    ):
        port = shader.GetInput(key)
        if (
            not port
            or port.GetTypeName() != data_type
            or port.GetAttr().GetConnections()
            or port.Get() != value
        ):
            raise ValueError(f"Expected literal {key} = {value}")

    # A second mesh can inherit the binding even without a local edit.
    for prim in stage.Traverse():
        if prim == casting:
            continue
        other = UsdShade.MaterialBindingAPI(prim)
        bound, _ = other.ComputeBoundMaterial(UsdShade.Tokens.preview)
        if bound:
            raise ValueError(f"Binding outside the finish on {prim.GetPath()}")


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


def check(source: Path, target: Path, *, roughness: float) -> None:
    """Check the saved preview finish and compare the entire authored layer.

    Args:
        source: Original unpainted receiver USDA.
        target: Saved copy to check without writing either file.
        roughness: Expected dimensionless roughness, 0.25 or 0.75.

    Raises:
        ValueError: Invalid receiver, missing finish or unexpected edits.
        Tf.ErrorException: OpenUSD could not read or compose a layer.
    """
    stage = _saved(target)
    _verify_surface(stage, roughness)

    # Reapply only the allowed edits to a fresh copy of the original. This
    # retains even metadata and small geometry changes below the fit budget.
    if stage.GetRootLayer().ExportToString() != _paint(source, roughness):
        raise ValueError("Unexpected changes outside the finish")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="original unpainted receiver USDA")
    parser.add_argument("target", type=Path, help="painted USDA to create or check")
    parser.add_argument("--roughness", required=True, type=float, choices=_ROUGHNESS)
    parser.add_argument("--check", action="store_true", help="check an existing copy")
    args = parser.parse_args()

    from pxr import Tf

    try:
        if args.check:
            check(args.source, args.target, roughness=args.roughness)
            print(f"{_CASTING} preview {_PAINT}, roughness {args.roughness}")
        else:
            write(args.source, args.target, roughness=args.roughness)
    except (ValueError, OSError, Tf.ErrorException) as error:
        parser.exit(1, f"{error}\n")
