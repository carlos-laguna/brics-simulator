"""Exercise real engine execution through the CLI and inspect exported results."""

import csv
import json
import os
import subprocess
import sys
import sysconfig
from pathlib import Path

import pytest


def _command() -> list[str]:
    if os.environ.get("BRICS_EXPECT_INSTALLED") == "1":
        return [str(Path(sysconfig.get_path("scripts")) / "brics")]
    return [sys.executable, "-m", "brics"]


@pytest.mark.parametrize(("time_step_s", "steps"), [(0.01, 40), (0.005, 80), (0.01, 0)])
def test_cli_records_reference_trajectory(
    tmp_path: Path, simulation_device: str, time_step_s: float, steps: int
) -> None:
    output = tmp_path / "run"
    result = subprocess.run(
        [
            *_command(),
            "free-fall",
            "--device",
            simulation_device,
            "--initial-height-m",
            "2.5",
            "--initial-velocity-z-m-s",
            "1.5",
            "--time-step-s",
            str(time_step_s),
            "--steps",
            str(steps),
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
    assert record["environment"]["device"]["alias"] == simulation_device
    assert record["environment"]["packages"]["newton"] == "1.6.1"
    assert record["environment"]["packages"]["warp-lang"] == "1.17.0"
    assert record["trajectory"]["sample_count"] == steps + 1
    with (output / "trajectory.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == steps + 1
    for index, row in enumerate(rows):
        time_s = index * time_step_s
        assert float(row["time_s"]) == pytest.approx(time_s, rel=0, abs=1e-6)
        assert float(row["height_m"]) == pytest.approx(
            2.5 + 1.5 * time_s - 0.5 * 9.81 * time_s * (time_s + time_step_s),
            rel=0,
            abs=1e-5,
        )
        assert float(row["velocity_z_m_s"]) == pytest.approx(
            1.5 - 9.81 * time_s, rel=0, abs=1e-5
        )


def test_cli_records_numerical_failure(tmp_path: Path, simulation_device: str) -> None:
    output = tmp_path / "overflow"
    result = subprocess.run(
        [
            *_command(),
            "free-fall",
            "--device",
            simulation_device,
            "--time-step-s",
            "1e20",
            "--steps",
            "1",
            "--output-dir",
            str(output),
        ],
        cwd=tmp_path,
        check=False,
        capture_output=True,
        text=True,
        timeout=180,
    )
    assert result.returncode == 1, result.stdout + result.stderr
    assert "Non-finite free-fall state" in result.stderr
    assert json.loads((output / "run.json").read_text())["status"] == "failed"
    assert not (output / "trajectory.csv").exists()
