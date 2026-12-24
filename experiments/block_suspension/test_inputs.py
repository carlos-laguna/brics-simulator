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
