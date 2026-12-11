"""Finite absolute differences shared by the two supported trajectory probes."""

from math import isfinite


def _absolute_difference(first: float, second: float) -> float:
    """Reject non-finite operands and subtraction overflow before aggregation."""
    difference = abs(first - second)
    if not all(map(isfinite, (first, second, difference))):
        raise ValueError("Non-finite trajectory difference")
    return difference
