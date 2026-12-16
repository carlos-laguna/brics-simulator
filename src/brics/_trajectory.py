"""Read typed observations from the four jointed suspension trajectories."""

from collections.abc import Iterator, Sequence
from dataclasses import fields
from functools import cache
from sys import float_info
from types import UnionType
from typing import Any, get_args, get_origin, get_type_hints

from brics._comparison import _absolute_difference

# A float declaration denotes a measurement even when both values are integers.
type _Leaves = dict[str, tuple[Any, bool]]


def _measurement_difference(a: float, b: float) -> float:
    """Subtract validated components without rounding a large integer first."""
    try:
        if type(a) is not type(b):
            integer, real = (a, b) if type(a) is int else (b, a)
            if abs(integer) > 2**float_info.mant_dig:
                numerator, denominator = real.as_integer_ratio()
                return abs(integer * denominator - numerator) / denominator
        return _absolute_difference(a, b)
    except OverflowError as error:
        raise ValueError("Non-finite trajectory difference") from error


@cache
def _members(record: type[Any]) -> tuple[tuple[str, Any], ...]:
    """Resolve forward references once, retaining dataclass declaration order."""
    hints = get_type_hints(record)
    return tuple((item.name, hints[item.name]) for item in fields(record))


@cache
def _shape(annotation: Any) -> tuple[bool, Any, tuple[Any, ...]]:
    """Sample fields are scalars, records or tuples, optionally unavailable."""
    optional = get_origin(annotation) is UnionType
    if optional:
        (annotation,) = (t for t in get_args(annotation) if t is not type(None))
    if get_origin(annotation) is tuple:
        return optional, tuple, get_args(annotation)
    return optional, annotation, ()


def _read(
    value: Any, annotation: Any, location: str, path: str, leaves: _Leaves
) -> None:
    optional, kind, components = _shape(annotation)
    if value is None and optional:
        leaves[path] = (None, False)
    elif kind is float and type(value) in (int, float):
        if not -float_info.max <= value <= float_info.max:
            raise ValueError(f"Non-finite {location}.{path}")
        leaves[path] = (value, True)
    elif type(value) is not kind:
        name = f"{location}.{path}" if path else location
        raise TypeError(f"{name} requires {kind.__name__}, got {type(value).__name__}")
    elif kind in (bool, int, str):
        leaves[path] = (value, False)
    elif kind is tuple:
        variable = components[-1] is Ellipsis
        if not variable and len(value) != len(components):
            raise TypeError(
                f"{location}.{path} requires a {len(components)}-component tuple"
            )
        leaves[f"{path}.count"] = (len(value), False)
        for i, item in enumerate(value):
            _read(
                item, components[0 if variable else i], location, f"{path}[{i}]", leaves
            )
    else:
        for name, member in _members(kind):
            child = f"{path}.{name}" if path else name
            _read(getattr(value, name), member, location, child, leaves)


def _checked_rows[T](
    rows: Sequence[T], sample_type: type[T], step_path: str, side: str
) -> Iterator[tuple[T, _Leaves]]:
    """Validate each side against its own origin, including the cached first row."""
    expected = None
    for index, row in enumerate(rows):
        location = f"{side}[{index}]"
        leaves: _Leaves = {}
        _read(row, sample_type, location, "", leaves)
        step, _ = leaves[step_path]
        if step < 0 or (expected is not None and step != expected):
            raise ValueError(
                f"Invalid {location}.{step_path} {step}, "
                f"expected {expected if expected is not None else 'a non-negative origin'}"
            )
        expected = step + 1
        yield row, leaves


def _validate_trajectories[T](
    reference: Sequence[T], candidate: Sequence[T], sample_type: type[T], step_path: str
) -> None:
    """Servo and wind diagnostics group vector components by whole field."""
    if len(reference) != len(candidate):
        raise ValueError(
            f"Trajectory sample counts differ: {len(reference)} != {len(candidate)}"
        )
    if not reference:
        raise ValueError("Trajectory comparison needs at least one sample")
    for side, rows in (("reference", reference), ("candidate", candidate)):
        for _ in _checked_rows(rows, sample_type, step_path, side):
            pass


def _compare_nested[T](
    reference: Sequence[T], candidate: Sequence[T], sample_type: type[T], step_path: str
) -> tuple[dict[str, float], int, tuple[str, T, T] | None]:
    """Compare placement leaves in reference order, then candidate-only paths."""
    if not reference or len(reference) != len(candidate):
        raise ValueError("Trajectories must be non-empty and equal length")
    maxima: dict[str, float] = {}
    discrete = 0
    first = None
    missing = (object(), False)
    for (a, left), (b, right) in zip(
        _checked_rows(reference, sample_type, step_path, "reference"),
        _checked_rows(candidate, sample_type, step_path, "candidate"),
        strict=True,
    ):
        for name in dict.fromkeys((*left, *right)):
            x, x_measured = left.get(name, missing)
            y, y_measured = right.get(name, missing)
            if x_measured and y_measured:
                maxima[name] = max(maxima.get(name, 0.0), _measurement_difference(x, y))
            elif x != y:
                discrete += 1
            if x != y and first is None:
                first = name, a, b
    return maxima, discrete, first
