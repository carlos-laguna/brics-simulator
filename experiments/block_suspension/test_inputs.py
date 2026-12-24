"""Input errors must surface before any optional imports."""

import pytest

from . import run


def test_unknown_case_and_non_boolean_grid_fail() -> None:
    with pytest.raises(ValueError, match="hang, swing or unload"):
        run("drop")
    with pytest.raises(TypeError, match="refined"):
        run("hang", refined=1)  # type: ignore[arg-type]
