"""CLI, records and failure lifecycle for servo runs and commanded probes."""

import builtins
import csv
import json
import os
import subprocess
import sys
import sysconfig
from pathlib import Path
from typing import Any

import pytest

from brics import cli, recording
from brics.actuation_probe import ActuationProbeConfig
from brics.examples.actuation import ActuationConfig
from brics.examples.free_fall import SimulationError


@pytest.mark.parametrize("probe", [False, True])
def test_wrong_configs_and_existing_outputs_never_start_execution(
    tmp_path: Path, probe: bool
) -> None:
    function = recording.record_actuation_probe if probe else recording.record_actuation
    with pytest.raises(TypeError):
        function(None, tmp_path / "invalid")
    assert not (tmp_path / "invalid").exists()
    config = ActuationProbeConfig() if probe else ActuationConfig()
    with pytest.raises(FileExistsError):
        function(config, tmp_path)


@pytest.mark.parametrize("probe", [False, True])
@pytest.mark.parametrize(
    "error",
    [
        SimulationError("missing device"),
        RuntimeError("unexpected engine failure"),
        ValueError("Non-finite comparison"),
    ],
)
def test_original_errors_are_recorded_and_reraised(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, probe: bool, error: Exception
) -> None:
    def fail(config: Any) -> Any:
        raise error

    monkeypatch.setattr(
        recording, "run_actuation_probe" if probe else "simulate_actuation", fail
    )
    output = tmp_path / "run"
    function = recording.record_actuation_probe if probe else recording.record_actuation
    config = ActuationProbeConfig() if probe else ActuationConfig()
    with pytest.raises(type(error)) as caught:
        function(config, output)
    assert caught.value is error
    record = json.loads((output / ("probe.json" if probe else "run.json")).read_text())
    assert record["status"] == "failed" and record["error"]["message"] == str(error)
    assert not (output / "trajectory.csv").exists()


@pytest.mark.parametrize("probe", [False, True])
def test_cli_help_never_imports_engine(
    monkeypatch: pytest.MonkeyPatch, probe: bool
) -> None:
    original = builtins.__import__

    def load(name: str, *args: Any, **kwargs: Any) -> Any:
        if name in ("newton", "warp", "mujoco", "mujoco_warp"):
            raise AssertionError(name)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", load)
    with pytest.raises(SystemExit) as caught:
        cli.main(
            (["determinism", "--scene", "actuation"] if probe else ["actuation"])
            + ["--help"]
        )
    assert caught.value.code == 0


@pytest.mark.parametrize(
    "arguments",
    [
        ["actuation", "--time-step-s", ".0015"],
        ["actuation", "--effort-limit-n", "18"],
        ["actuation", "--steps", "-1"],
        ["actuation", "--initial-angle-rad", ".1"],
        ["determinism", "--scene", "actuation", "--snapshot-step", "2500"],
        ["determinism", "--scene", "actuation", "--tolerance", ".001"],
        ["determinism", "--scene", "actuation", "--mass-kg", "2"],
    ],
)
def test_invalid_cli_fails_before_output(tmp_path: Path, arguments: list[str]) -> None:
    output = tmp_path / "invalid"
    with pytest.raises(SystemExit) as caught:
        cli.main([*arguments, "--output-dir", str(output)])
    assert caught.value.code == 2 and not output.exists()


@pytest.mark.parametrize("probe", [False, True])
def test_installed_cli_records_raw_absolute_input_and_force_times(
    simulation_device: str, tmp_path: Path, probe: bool
) -> None:
    command = (
        [str(Path(sysconfig.get_path("scripts")) / "brics")]
        if os.environ.get("BRICS_EXPECT_INSTALLED") == "1"
        else [sys.executable, "-m", "brics"]
    )
    output = tmp_path / "actual"
    args = (
        [
            "determinism",
            "--scene",
            "actuation",
            "--snapshot-step",
            "20",
            "--destination",
            "divergent",
        ]
        if probe
        else ["actuation"]
    )
    result = subprocess.run(
        [
            *command,
            *args,
            "--sequence",
            "lower-limit",
            "--steps",
            "40",
            "--device",
            simulation_device,
            "--output-dir",
            str(output),
        ],
        check=False,
        capture_output=True,
        text=True,
        timeout=90,
    )
    assert result.returncode == 0, result.stderr
    record = json.loads((output / ("probe.json" if probe else "run.json")).read_text())
    assert record["status"] == "completed"
    rows = list(
        csv.DictReader(
            (output / ("reference.csv" if probe else "trajectory.csv")).open()
        )
    )
    assert len(rows) == 41
    assert (
        rows[0]["actuator_effort_n"]
        == rows[0]["tension_n"]
        == rows[0]["native_input_m_s"]
        == ""
    )
    for k, row in enumerate(rows[1:], 1):
        assert (
            float(row["command_time_s"])
            == float(row["tension_time_s"])
            == float(row["actuator_time_s"])
            == (k - 1) * 0.002
        )
        assert float(row["time_s"]) == k * 0.002
        assert float(row["requested_velocity_z_world_m_s"]) == -0.08
        assert float(row["applied_velocity_z_world_m_s"]) == -0.05
        assert float(row["actuator_effort_n"]) != float(
            row["applied_velocity_z_world_m_s"]
        )
    assert float(rows[-1]["joint_position_m"]) < -0.001
    if probe:
        assert (
            record["results"]["replay"]["identical"]
            and record["results"]["restore"]["identical"]
        )
        restored = list(csv.DictReader((output / "restored.csv").open()))
        assert restored == rows[20:]
        assert record["checkpoint"]["divergent_history"]


def test_output_failure_cannot_publish_completed_run(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from tests.test_actuation_probe import samples

    monkeypatch.setattr(recording, "simulate_actuation", lambda config: samples())
    monkeypatch.setattr(recording, "_device_details", lambda device: {})
    original = recording._write_record

    def fail_completion(path: Path, record: dict[str, Any]) -> None:
        if record["status"] == "completed":
            raise OSError("output failed")
        original(path, record)

    monkeypatch.setattr(recording, "_write_record", fail_completion)
    output = tmp_path / "failure"
    with pytest.raises(OSError, match="output failed"):
        recording.record_actuation(ActuationConfig(), output)
    assert json.loads((output / "run.json").read_text())["status"] == "failed"


@pytest.mark.parametrize("fault", ["command", "force-time", "nonfinite"])
def test_corrupt_restored_observation_distinguishes_mismatch_from_execution_failure(
    simulation_device: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    from dataclasses import replace

    from brics.examples import actuation

    original = actuation._ActuationScene.restore

    def corrupt(self: Any, checkpoint: Any) -> None:
        original(self, checkpoint)
        self.sample = replace(
            self.sample,
            **(
                {"native_input_m_s": 0.0}
                if fault == "command"
                else {"actuator_time_s": 0.0}
                if fault == "force-time"
                else {"actuator_effort_n": float("nan")}
            ),
        )

    monkeypatch.setattr(actuation._ActuationScene, "restore", corrupt)
    output = tmp_path / "corrupt"
    scene = ActuationConfig(
        device=simulation_device,
        steps=40,
        commands=(actuation.VelocityCommand(0, -0.05),),
    )
    config = ActuationProbeConfig(scene, 20)
    if fault == "nonfinite":
        with pytest.raises(ValueError, match="Non-finite"):
            recording.record_actuation_probe(config, output)
    else:
        report = recording.record_actuation_probe(config, output)
        assert (
            report.replay.identical
            and not report.restore.identical
            and not report.passed
        )
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == ("failed" if fault == "nonfinite" else "completed")


def test_cli_reports_completed_difference_and_unexpected_failure(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from types import SimpleNamespace

    args = [
        "determinism",
        "--scene",
        "actuation",
        "--output-dir",
        str(tmp_path / "probe"),
    ]
    monkeypatch.setattr(
        cli, "record_actuation_probe", lambda *args: SimpleNamespace(passed=False)
    )
    assert cli.main(args) == 1

    def fail(*args: Any) -> None:
        raise RuntimeError("unexpected")

    monkeypatch.setattr(cli, "record_actuation_probe", fail)
    with pytest.raises(RuntimeError, match="unexpected"):
        cli.main(args)
