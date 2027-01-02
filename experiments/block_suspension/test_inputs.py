"""Input errors must surface before any optional imports."""

from pathlib import Path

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


def test_view_protects_existing_paths_before_starting_the_engine(
    tmp_path: Path,
) -> None:
    from .view import write

    target = tmp_path / "test.svg"
    target.write_bytes(b"keep")
    link = tmp_path / "link.svg"
    link.symlink_to(tmp_path / "missing")
    for path in (target, link):
        with pytest.raises(FileExistsError):
            write(path)
    assert target.read_bytes() == b"keep" and link.is_symlink()
    assert not link.exists()
    with pytest.raises(ValueError, match="svg"):
        write(target.with_suffix(".png"))
    with pytest.raises(TypeError, match="refined"):
        write(tmp_path / "new.svg", refined=1)  # type: ignore[arg-type]


def test_replay_rejects_invalid_destinations_before_simulating(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from . import seat, strike
    from .replay import write

    def forbidden(*args: object, **kwargs: object) -> None:
        pytest.fail("Started a trial for an invalid destination")

    monkeypatch.setattr(seat, "run", forbidden)
    monkeypatch.setattr(strike, "run", forbidden)
    target = tmp_path / "keep.html"
    target.write_bytes(b"keep")
    link = tmp_path / "link.html"
    link.symlink_to(tmp_path / "missing")
    for path in (target, link):
        with pytest.raises(FileExistsError):
            write(path)
    assert target.read_bytes() == b"keep" and link.is_symlink() and not link.exists()
    with pytest.raises(ValueError, match="html"):
        write(tmp_path / "wrong.svg")
    with pytest.raises(NotADirectoryError):
        write(tmp_path / "missing" / "page.html")
