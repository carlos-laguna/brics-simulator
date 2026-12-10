"""Host command contract and actual installed pendulum records."""

import csv
import json
import os
import subprocess
import sys
import sysconfig
from pathlib import Path

import pytest

from brics import cli
from brics.examples.pendulum import PendulumConfig


@pytest.mark.parametrize(
    "arguments",
    [
        ["--initial-angle-rad", "0.06"],
        ["--mass-kg", "nan"],
        ["--steps", "-1"],
        ["--time-step-s", "0.01"],
        ["--initial-extension-m", "-0.02"],
        ["--initial-radial-velocity-m-s", "0.1"],
        ["--initial-extension-m", "-0.01", "--time-step-s", "0.001"],
    ],
)
def test_invalid_pendulum_cli_exits_two_before_output(
    tmp_path: Path, arguments: list[str]
) -> None:
    output = tmp_path / "invalid"
    with pytest.raises(SystemExit) as caught:
        cli.main(["pendulum", "--output-dir", str(output), *arguments])
    assert caught.value.code == 2
    assert not output.exists()


def test_pendulum_help_needs_no_engine(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as caught:
        cli.main(["pendulum", "--help"])
    assert caught.value.code == 0
    assert "--nominal-length-m" in capsys.readouterr().out


def test_cli_preserves_transition_inputs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    received = []
    monkeypatch.setattr(
        cli, "record_pendulum", lambda config, output: received.append(config)
    )
    assert (
        cli.main(
            [
                "pendulum",
                "--initial-extension-m",
                "-0.01",
                "--initial-radial-velocity-m-s",
                "0.08",
                "--time-step-s",
                "0.0005",
                "--steps",
                "400",
                "--output-dir",
                str(tmp_path),
            ]
        )
        == 0
    )
    assert received[0].initial_extension_m == -0.01
    assert received[0].initial_radial_velocity_m_s == 0.08


def test_cli_preserves_all_explicit_parameters(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    received: list[tuple[PendulumConfig, Path]] = []

    def record(config: PendulumConfig, output: Path) -> None:
        received.append((config, output))

    monkeypatch.setattr(cli, "record_pendulum", record)
    assert (
        cli.main(
            [
                "pendulum",
                "--nominal-length-m",
                "1.5",
                "--mass-kg",
                "2",
                "--gravity-z-m-s2",
                "-3",
                "--initial-angle-rad",
                "-0.02",
                "--time-step-s",
                "0.001",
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
    assert received == [
        (PendulumConfig(1.5, 2.0, -0.02, -3.0, 0.001, 0, "cpu"), tmp_path)
    ]


@pytest.mark.parametrize("steps", [0, 10])
def test_installed_pendulum_cli_records_state_and_force_times(
    tmp_path: Path, simulation_device: str, steps: int
) -> None:
    command = (
        [str(Path(sysconfig.get_path("scripts")) / "brics")]
        if os.environ.get("BRICS_EXPECT_INSTALLED") == "1"
        else [sys.executable, "-m", "brics"]
    )
    output = tmp_path / "run"
    result = subprocess.run(
        [
            *command,
            "pendulum",
            "--device",
            simulation_device,
            "--steps",
            str(steps),
            "--initial-angle-rad",
            "0",
            "--output-dir",
            str(output),
        ],
        cwd=tmp_path,
        check=False,
        capture_output=True,
        text=True,
        timeout=180,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "completed"
    assert record["backend"]["execution"] == (
        "MuJoCo C" if simulation_device == "cpu" else "MuJoCo Warp"
    )
    assert record["environment"]["packages"]["mujoco"] == "3.12.0"
    assert record["environment"]["packages"]["mujoco-warp"] == "3.12.0"
    with (output / "trajectory.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == steps + 1
    assert rows[0]["tension_n"] == rows[0]["tension_time_s"] == ""
    for i, row in enumerate(rows):
        assert float(row["time_s"]) == i * 0.002
        assert float(row["position_z_world_m"]) == pytest.approx(-1.0004, abs=4e-5)
        if i:
            assert float(row["tension_time_s"]) == (i - 1) * 0.002
            assert float(row["tension_n"]) > 0


def test_unavailable_device_is_recorded_and_exits_one(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    from brics import recording
    from brics.examples.free_fall import SimulationError

    def fail(config: PendulumConfig) -> None:
        raise SimulationError("Requested device cuda:7 is unavailable")

    monkeypatch.setattr(recording, "simulate_pendulum", fail)
    output = tmp_path / "unavailable"
    assert (
        cli.main(["pendulum", "--device", "cuda:7", "--output-dir", str(output)]) == 1
    )
    assert "cuda:7 is unavailable" in capsys.readouterr().err
    assert json.loads((output / "run.json").read_text())["status"] == "failed"
    assert not (output / "trajectory.csv").exists()


def test_unexpected_backend_failure_keeps_traceback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def fail(config: PendulumConfig, output: Path) -> None:
        raise KeyError("backend bug")

    monkeypatch.setattr(cli, "record_pendulum", fail)
    with pytest.raises(KeyError, match="backend bug"):
        cli.main(["pendulum", "--output-dir", str(tmp_path)])


@pytest.mark.parametrize(
    "extension,speed", [(-0.01, -0.08), (-0.01, 0.08), (0.0004, -0.08)]
)
def test_installed_cli_records_slack_and_loading_transitions(
    tmp_path: Path, simulation_device: str, extension: float, speed: float
) -> None:
    command = (
        [str(Path(sysconfig.get_path("scripts")) / "brics")]
        if os.environ.get("BRICS_EXPECT_INSTALLED") == "1"
        else [sys.executable, "-m", "brics"]
    )
    output = tmp_path / "transition"
    result = subprocess.run(
        [
            *command,
            "pendulum",
            "--device",
            simulation_device,
            "--initial-extension-m",
            str(extension),
            "--initial-radial-velocity-m-s",
            str(speed),
            "--initial-angle-rad",
            "0",
            "--time-step-s",
            "0.0005",
            "--steps",
            "400",
            "--output-dir",
            str(output),
        ],
        cwd=tmp_path,
        check=False,
        capture_output=True,
        text=True,
        timeout=180,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "completed"
    assert record["parameters"]["initial_extension_m"] == extension
    assert record["parameters"]["initial_radial_velocity_m_s"] == speed
    with (output / "trajectory.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 401
    assert rows[0]["loading_state"] == rows[0]["tension_n"] == ""
    assert float(rows[0]["position_z_world_m"]) == pytest.approx(
        -1 - extension, abs=1e-7
    )
    assert float(rows[0]["velocity_z_world_m_s"]) == pytest.approx(-speed, abs=1e-8)
    assert any(row["geometry_state"] == "slack" for row in rows)
    assert any(row["loading_state"] == "unloaded" for row in rows[1:])
    assert rows[-1]["loading_state"] == "loaded"
    impulse = 0.0
    for i, row in enumerate(rows[1:], 1):
        assert float(row["tension_time_s"]) == (i - 1) * 0.0005
        assert float(row["time_s"]) == i * 0.0005
        assert float(row["tension_n"]) >= 0
        impulse += float(row["tension_n"]) * 0.0005
    net_momentum = float(rows[-1]["velocity_z_world_m_s"]) - float(
        rows[0]["velocity_z_world_m_s"]
    )
    assert net_momentum == pytest.approx(impulse - 9.81 * 0.2, abs=1e-5, rel=0)
