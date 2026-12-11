"""Probe input/output failures; physics is covered by real-engine references."""

import builtins
import json
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest

from brics import cli, recording
from brics.examples.free_fall import SimulationError
from brics.examples.pendulum import PendulumConfig, capture_pendulum, continue_pendulum
from brics.pendulum_probe import PendulumProbeConfig


def _config() -> PendulumProbeConfig:
    return PendulumProbeConfig(PendulumConfig(steps=4, device="cpu"), 1)


def test_wrong_probe_config_fails_before_output(tmp_path: Path) -> None:
    output = tmp_path / "probe"
    with pytest.raises(TypeError, match="PendulumProbeConfig"):
        recording.record_pendulum_probe(PendulumConfig(), output)  # type: ignore[arg-type]
    assert not output.exists()


def test_existing_probe_is_never_overwritten(tmp_path: Path) -> None:
    sentinel = tmp_path / "probe.json"
    sentinel.write_text("original")
    with pytest.raises(FileExistsError, match="already exists"):
        recording.record_pendulum_probe(_config(), tmp_path)
    assert sentinel.read_text() == "original"


@pytest.mark.parametrize(
    "failure",
    [
        SimulationError("device unavailable"),
        KeyError("native bug"),
        ValueError("Non-finite sample"),
    ],
)
def test_execution_failures_preserve_original_exception_and_record(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    failure: Exception,
) -> None:
    def fail(config: PendulumProbeConfig) -> Any:
        raise failure

    monkeypatch.setattr(recording, "run_pendulum_probe", fail)
    with pytest.raises(type(failure)) as caught:
        recording.record_pendulum_probe(_config(), tmp_path / "probe")
    assert caught.value is failure
    record = json.loads((tmp_path / "probe" / "probe.json").read_text())
    assert record["status"] == "failed"
    assert record["error"]["type"] == type(failure).__name__
    assert "results" not in record


def test_output_failure_before_probe_never_runs_engine(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def fail(*args: Any) -> None:
        raise OSError("disk unavailable")

    def unexpected(*args: Any) -> None:
        pytest.fail("engine must not run before running record is written")

    monkeypatch.setattr(recording, "_write_record", fail)
    monkeypatch.setattr(recording, "run_pendulum_probe", unexpected)
    with pytest.raises(OSError, match="disk unavailable"):
        recording.record_pendulum_probe(_config(), tmp_path / "probe")


@pytest.mark.parametrize("missing", ["newton", "warp", "mujoco", "mujoco_warp"])
def test_probe_records_missing_optional_dependency(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    missing: str,
) -> None:
    original = builtins.__import__

    def missing_import(name: str, *args: Any, **kwargs: Any) -> ModuleType:
        if name == "mujoco":
            raise ModuleNotFoundError(name=missing)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", missing_import)
    with pytest.raises(SimulationError, match=r"brics\[newton\]"):
        recording.record_pendulum_probe(_config(), tmp_path / "probe")
    assert (
        json.loads((tmp_path / "probe" / "probe.json").read_text())["status"]
        == "failed"
    )


@pytest.mark.parametrize(
    "arguments",
    [
        ["--steps", "4", "--snapshot-step", "4"],
        ["--snapshot-step", "-1"],
        ["--tolerance", "1e-6"],
        ["--initial-extension-m", "-0.01"],
        ["--steps", "3001"],
    ],
)
def test_invalid_cli_contract_precedes_output(
    tmp_path: Path,
    arguments: list[str],
) -> None:
    output = tmp_path / "invalid"
    with pytest.raises(SystemExit) as caught:
        cli.main(
            [
                "determinism",
                "--scene",
                "pendulum",
                "--output-dir",
                str(output),
                *arguments,
            ]
        )
    assert caught.value.code == 2
    assert not output.exists()


def test_help_imports_no_engine(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    original = builtins.__import__

    def forbidden(name: str, *args: Any, **kwargs: Any) -> ModuleType:
        if name in {"newton", "warp", "mujoco", "mujoco_warp"}:
            pytest.fail("help imported an optional engine")
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", forbidden)
    with pytest.raises(SystemExit) as caught:
        cli.main(["determinism", "--scene", "pendulum", "--help"])
    assert caught.value.code == 0
    assert "--destination" in capsys.readouterr().out
    with pytest.raises(TypeError, match="PendulumCheckpoint"):
        continue_pendulum(None)  # type: ignore[arg-type]
    for invalid in (-1, 5):
        with pytest.raises(ValueError, match="budget"):
            capture_pendulum(PendulumConfig(steps=4), invalid)


def test_cli_reports_completed_difference_and_runtime_error(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    from types import SimpleNamespace

    monkeypatch.setattr(
        cli, "record_pendulum_probe", lambda *args: SimpleNamespace(passed=False)
    )
    arguments = ["determinism", "--scene", "pendulum", "--output-dir", str(tmp_path)]
    assert cli.main(arguments) == 1
    assert "probe failed" in capsys.readouterr().err

    def fail(*args: Any) -> Any:
        raise SimulationError("device unavailable")

    monkeypatch.setattr(cli, "record_pendulum_probe", fail)
    assert cli.main(arguments) == 1
    assert "device unavailable" in capsys.readouterr().err
