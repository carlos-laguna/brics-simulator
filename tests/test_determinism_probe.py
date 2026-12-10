"""Engine determinism reference cases: replay and restore on the free-fall scene."""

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


@pytest.mark.parametrize("snapshot_step", [1, 20, 39])
def test_replay_and_restore_are_exact_on_this_scene(
    simulation_device: str, snapshot_step: int
) -> None:
    from brics.determinism import DeterminismProbeConfig, run_determinism_probe

    config = DeterminismProbeConfig(
        steps=40, snapshot_step=snapshot_step, device=simulation_device
    )
    report = run_determinism_probe(config)

    # The probe's purpose is the strong claim. If a device or engine version
    # stops being exact here, this failure is the finding to record, and any
    # relaxation must be a deliberate, documented tolerance decision.
    assert report.replay.identical, report
    assert report.restore.identical, report
    assert report.passed
    assert report.replay.sample_count == 41
    assert report.restore.sample_count == 41 - snapshot_step


def test_cli_records_passed_probe(tmp_path: Path, simulation_device: str) -> None:
    output = tmp_path / "probe"
    result = subprocess.run(
        [
            *_command(),
            "determinism",
            "--device",
            simulation_device,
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
    assert "passed" in result.stdout
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == "completed"
    assert record["results"]["passed"] is True
    assert record["results"]["replay"]["identical"] is True
    assert record["results"]["restore"]["identical"] is True
    assert record["results"]["replay"]["max_abs_height_difference_m"] == 0.0
    assert record["environment"]["device"]["alias"] == simulation_device
    assert record["probe"]["checks"] == ["replay", "restore"]
