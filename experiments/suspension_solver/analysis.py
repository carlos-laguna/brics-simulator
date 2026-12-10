"""Simulator-independent measurements for the unsupported suspension spike."""

import itertools
import json
from collections.abc import Sequence
from math import isfinite
from pathlib import Path
from typing import Any


def estimate_period_s(
    times_s: Sequence[float], angles_rad: Sequence[float]
) -> float | None:
    """Average downward-crossing periods, interpolating between aligned samples.

    Args:
        times_s: Finite, strictly increasing sample times in seconds.
        angles_rad: Finite signed angles in radians at those times.

    Returns:
        Mean period in seconds, or None when fewer than two crossings exist.

    Raises:
        ValueError: If input lengths, times or finite-value requirements fail.
    """
    if len(times_s) != len(angles_rad):
        raise ValueError("Period inputs must have matching lengths")
    if not all(isfinite(value) for value in (*times_s, *angles_rad)):
        raise ValueError("Period inputs must be finite")
    if any(second <= first for first, second in itertools.pairwise(times_s)):
        raise ValueError("Period sample times must increase strictly")
    crossings = []
    for index in range(1, len(times_s)):
        previous, current = angles_rad[index - 1], angles_rad[index]
        if previous > 0 >= current:
            fraction = previous / (previous - current)
            crossings.append(
                times_s[index - 1] + fraction * (times_s[index] - times_s[index - 1])
            )
    if len(crossings) < 2:
        return None
    return (crossings[-1] - crossings[0]) / (len(crossings) - 1)


def force_summary(forces_n: Sequence[float | None]) -> dict[str, float | int] | None:
    """Summarise signed tensile forces; preserve missing channels and compression.

    Args:
        forces_n: Model outputs in newtons, positive in tension. None is missing.

    Returns:
        Statistics over available samples, or None if the channel is absent.

    Raises:
        ValueError: If any available value is non-finite.
    """
    values = [value for value in forces_n if value is not None]
    if not values:
        return None
    if not all(map(isfinite, values)):
        raise ValueError("Force samples must be finite or explicitly unavailable")
    return {
        "sample_count": len(values),
        "minimum_n": min(values),
        "maximum_n": max(values),
        "mean_n": sum(values) / len(values),
        "zero_fraction": sum(value == 0.0 for value in values) / len(values),
        "compression_count": sum(value < 0.0 for value in values),
    }


def compare(reference: list[dict], repeated: list[dict]) -> dict[str, Any]:
    """Compare all numeric observables in non-empty, time-aligned trajectories.

    Args:
        reference: First run, with numeric scalars/lists and missing values.
        repeated: Fresh-model replay with exactly the same keys and sample times.

    Returns:
        Maximum absolute difference per field and exact numerical equality.
        Differences retain each field's own units; they are never aggregated.

    Raises:
        ValueError: If structure, timestamps or finite-value requirements fail.
    """
    if not reference or len(reference) != len(repeated):
        raise ValueError("Comparison requires equal, non-empty trajectories")
    maxima: dict[str, float] = {}
    for first, second in zip(reference, repeated, strict=True):
        if first.keys() != second.keys() or first["time_s"] != second["time_s"]:
            raise ValueError("Comparison requires aligned fields and times")
        for key in first:
            one, two = first[key], second[key]
            if one is None or two is None:
                if one is not two:
                    raise ValueError("Comparison has mismatched missing values")
                continue
            left = one if isinstance(one, list) else [one]
            right = two if isinstance(two, list) else [two]
            if len(left) != len(right):
                raise ValueError("Comparison has mismatched array shapes")
            if not all(map(isfinite, (*left, *right))):
                raise ValueError("Comparison requires finite observations")
            difference = max(abs(a - b) for a, b in zip(left, right, strict=True))
            maxima[key] = max(maxima.get(key, 0.0), difference)
    return {
        "sample_count": len(reference),
        "exact": all(value == 0.0 for value in maxima.values()),
        "max_abs_difference": maxima,
    }


def write_json(path: Path, result: Any) -> None:
    """Write finite JSON to a new path, preserving unavailable fields as null.

    Args:
        path: New output file, whose parent must already exist.
        result: JSON-compatible data; NaN and infinity are rejected before writing.

    Raises:
        ValueError: If data contains non-finite numbers.
        FileExistsError: If the path already exists.
    """
    encoded = json.dumps(result, indent=2, allow_nan=False) + "\n"
    with path.open("x") as stream:
        stream.write(encoded)
