"""Scalar conversion shared by the supported scene and probe configurations."""

from numbers import Real


def _real_float(value: object, name: str) -> float:
    """Convert a real scalar to a plain float; reject booleans and non-real values.

    Callers own finiteness and domain bounds. Conversion makes accepted numeric
    types usable by both the engine and JSON records without importing NumPy.
    """
    if isinstance(value, bool) or not isinstance(value, Real):
        raise TypeError(f"{name} must be a real number, excluding booleans")
    return float(value)
