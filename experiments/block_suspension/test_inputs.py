"""Input errors must surface before any optional imports."""

import pytest

from . import run


def test_unknown_case_and_non_boolean_grid_fail() -> None:
    with pytest.raises(ValueError, match="hang, swing or unload"):
        run("drop")
    with pytest.raises(TypeError, match="refined"):
        run("hang", refined=1)  # type: ignore[arg-type]


def test_invalid_travel_request_fails_without_an_engine() -> None:
    from .travel import run as drive

    with pytest.raises(ValueError, match="hold or travel"):
        drive("swing")
    with pytest.raises(ValueError, match="hold or travel"):
        drive(float("nan"))  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="refined"):
        drive("travel", refined=1)  # type: ignore[arg-type]


def test_invalid_seat_cases_fail_before_optional_imports() -> None:
    from .seat import run as lower

    with pytest.raises(ValueError, match="seat, stop or short"):
        lower("travel")
    with pytest.raises(ValueError, match="time constant"):
        lower("seat", time_constant_s=float("nan"))
    with pytest.raises(TypeError, match="refined"):
        lower("short", refined=1)  # type: ignore[arg-type]


def test_bad_strike_requests_fail_without_an_engine() -> None:
    from .strike import run as strike

    with pytest.raises(ValueError, match="centred, offset or nearby"):
        strike("seat")
    with pytest.raises(ValueError, match="time constant"):
        strike("offset", time_constant_s=0.0)
    with pytest.raises(TypeError, match="refined"):
        strike("centred", refined=1)  # type: ignore[arg-type]
