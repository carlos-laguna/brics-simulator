"""Check determinism CLI parsing and exit codes without simulation dependencies."""

from pathlib import Path

import pytest

from brics import cli
from brics.determinism import (
    DeterminismProbeConfig,
    DeterminismProbeReport,
    TrajectoryComparison,
)
from brics.examples.free_fall import SimulationError


def _report(passed: bool) -> DeterminismProbeReport:
    comparison = TrajectoryComparison(
        sample_count=41,
        max_abs_height_difference_m=0.0 if passed else 2e-6,
        max_abs_velocity_difference_m_s=0.0,
    )
    return DeterminismProbeReport(replay=comparison, restore=comparison, passed=passed)


def test_help_does_not_require_simulator(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as result:
        cli.main(["determinism", "--help"])
    assert result.value.code == 0
    assert "--snapshot-step" in capsys.readouterr().out


@pytest.mark.parametrize(
    "arguments",
    [
        ["--steps", "10", "--snapshot-step", "10"],
        ["--snapshot-step", "0"],
        ["--tolerance", "-1"],
        ["--steps", "1"],
    ],
)
def test_invalid_cli_input_exits_two_without_creating_output(
    tmp_path: Path, arguments: list[str], capsys: pytest.CaptureFixture[str]
) -> None:
    output = tmp_path / "invalid"
    with pytest.raises(SystemExit) as result:
        cli.main(["determinism", "--output-dir", str(output), *arguments])
    assert result.value.code == 2
    assert "error:" in capsys.readouterr().err
    assert not output.exists()


def test_cli_passes_explicit_parameters_to_recorder(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    received: list[tuple[DeterminismProbeConfig, Path]] = []

    def record(config: DeterminismProbeConfig, output: Path) -> DeterminismProbeReport:
        received.append((config, output))
        return _report(passed=True)

    monkeypatch.setattr(cli, "record_determinism_probe", record)
    assert (
        cli.main(
            [
                "determinism",
                "--time-step-s",
                "0.005",
                "--steps",
                "80",
                "--snapshot-step",
                "40",
                "--tolerance",
                "1e-6",
                "--device",
                "cpu",
                "--output-dir",
                str(tmp_path),
            ]
        )
        == 0
    )
    assert received == [(DeterminismProbeConfig(0.005, 80, 40, 1e-6, "cpu"), tmp_path)]
    assert "passed" in capsys.readouterr().out


def test_detected_nondeterminism_exits_one_with_a_clear_message(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    monkeypatch.setattr(
        cli, "record_determinism_probe", lambda config, output: _report(passed=False)
    )
    assert cli.main(["determinism", "--output-dir", str(tmp_path)]) == 1
    captured = capsys.readouterr()
    assert "determinism probe failed" in captured.err
    assert str(tmp_path) in captured.err


def test_expected_runtime_failure_exits_one(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    def fail(config: DeterminismProbeConfig, output: Path) -> DeterminismProbeReport:
        raise SimulationError("Requested device is unavailable")

    monkeypatch.setattr(cli, "record_determinism_probe", fail)
    assert cli.main(["determinism", "--output-dir", str(tmp_path)]) == 1
    assert "Requested device is unavailable" in capsys.readouterr().err


def test_unexpected_runtime_failure_keeps_traceback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def fail(config: DeterminismProbeConfig, output: Path) -> DeterminismProbeReport:
        raise KeyError("backend bug")

    monkeypatch.setattr(cli, "record_determinism_probe", fail)
    with pytest.raises(KeyError, match="backend bug"):
        cli.main(["determinism", "--output-dir", str(tmp_path)])
