"""Check CLI parsing and errors without requiring simulation dependencies."""

from pathlib import Path

import pytest

from brics import cli
from brics.examples.free_fall import FreeFallConfig, SimulationError


def test_help_does_not_require_simulator(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as result:
        cli.main(["free-fall", "--help"])
    assert result.value.code == 0
    assert "--time-step-s" in capsys.readouterr().out


@pytest.mark.parametrize(
    "arguments", [["--steps", "-1"], ["--steps", "1.5"], ["--time-step-s", "nan"]]
)
def test_invalid_cli_input_exits_two_without_creating_output(
    tmp_path: Path, arguments: list[str], capsys: pytest.CaptureFixture[str]
) -> None:
    output = tmp_path / "invalid"
    with pytest.raises(SystemExit) as result:
        cli.main(["free-fall", "--output-dir", str(output), *arguments])
    assert result.value.code == 2
    assert "error:" in capsys.readouterr().err
    assert not output.exists()


def test_cli_passes_explicit_parameters_to_runner(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    received: list[tuple[FreeFallConfig, Path]] = []

    def record(config: FreeFallConfig, output: Path) -> None:
        received.append((config, output))

    monkeypatch.setattr(cli, "record_free_fall", record)
    assert (
        cli.main(
            [
                "free-fall",
                "--initial-height-m",
                "2.5",
                "--initial-velocity-z-m-s",
                "-1.5",
                "--gravity-z-m-s2",
                "-3.0",
                "--time-step-s",
                "0.005",
                "--steps",
                "0",
                "--device",
                "cpu",
                "--output-dir",
                str(tmp_path),
            ]
        )
        == 0
    )
    assert received == [(FreeFallConfig(2.5, -1.5, -3.0, 0.005, 0, "cpu"), tmp_path)]


def test_expected_runtime_failure_exits_one(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    def fail(config: FreeFallConfig, output: Path) -> None:
        raise SimulationError("Requested device is unavailable")

    monkeypatch.setattr(cli, "record_free_fall", fail)
    assert cli.main(["free-fall", "--output-dir", str(tmp_path)]) == 1
    assert "Requested device is unavailable" in capsys.readouterr().err


def test_unexpected_runtime_failure_keeps_traceback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def fail(config: FreeFallConfig, output: Path) -> None:
        raise KeyError("backend bug")

    monkeypatch.setattr(cli, "record_free_fall", fail)
    with pytest.raises(KeyError, match="backend bug"):
        cli.main(["free-fall", "--output-dir", str(tmp_path)])
