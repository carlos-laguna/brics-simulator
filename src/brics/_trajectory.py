"""Read typed observations from the four jointed suspension trajectories."""

from collections.abc import Iterator, Sequence
from dataclasses import fields
from functools import cache
from operator import attrgetter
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


def _check_number(value: object, location: str, path: str) -> None:
    if type(value) is not int and type(value) is not float:
        raise TypeError(
            f"{location}.{path} requires a number, got {type(value).__name__}"
        )
    if not -float_info.max <= value <= float_info.max:
        raise ValueError(f"Non-finite {location}.{path}")


def _read(
    value: Any, annotation: Any, location: str, path: str, leaves: _Leaves | None
) -> None:
    """Validate declared fields and collect indexed leaves only for placement."""
    optional, kind, components = _shape(annotation)
    if value is None and optional:
        if leaves is not None:
            leaves[path] = (None, False)
        return
    if kind is float:
        _check_number(value, location, path)
    elif type(value) is not kind:
        name = f"{location}.{path}" if path else location
        raise TypeError(f"{name} requires {kind.__name__}, got {type(value).__name__}")
    elif kind is tuple:
        variable = components[-1] is Ellipsis
        if not variable and len(value) != len(components):
            raise TypeError(
                f"{location}.{path} requires a {len(components)}-component tuple"
            )
        if leaves is not None:
            leaves[f"{path}.count"] = (len(value), False)
        for i, item in enumerate(value):
            component = components[0 if variable else i]
            if leaves is None and component is float:
                _check_number(item, location, path)
            else:
                _read(item, component, location, f"{path}[{i}]", leaves)
        return
    elif kind not in (bool, int, str):
        for name, member in _members(kind):
            child = f"{path}.{name}" if path else name
            _read(getattr(value, name), member, location, child, leaves)
        return
    if leaves is not None:
        leaves[path] = (value, kind is float)


def _next_step(step: int, expected: int | None, location: str) -> int:
    if step < 0 or (expected is not None and step != expected):
        raise ValueError(
            f"Invalid {location} {step}, "
            f"expected {expected if expected is not None else 'a non-negative origin'}"
        )
    return step + 1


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
        expected = _next_step(step, expected, f"{location}.{step_path}")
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
    step = attrgetter(step_path)
    for side, rows in (("reference", reference), ("candidate", candidate)):
        expected = None
        for i, row in enumerate(rows):
            location = f"{side}[{i}]"
            _read(row, sample_type, location, "", None)
            expected = _next_step(step(row), expected, f"{location}.{step_path}")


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
