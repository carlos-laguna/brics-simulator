"""Real-engine recorded replay/restore and fault detection through the whole probe."""

import json
import os
import subprocess
import sys
import sysconfig
from dataclasses import asdict, replace
from pathlib import Path
from typing import Any

import pytest

from brics.examples import pendulum
from brics.examples.pendulum import PendulumConfig
from brics.pendulum_probe import PendulumProbeConfig, run_pendulum_probe
from brics.recording import record_pendulum_probe


@pytest.mark.parametrize("destination", ["fresh", "divergent"])
def test_recorded_probe_retains_full_absolute_evidence(
    tmp_path: Path,
    simulation_device: str,
    destination: Any,
) -> None:
    scene = PendulumConfig(
        device=simulation_device,
        steps=400,
        time_step_s=0.0005,
        initial_radial_velocity_m_s=-0.08,
        initial_angle_rad=0,
    )
    config = PendulumProbeConfig(scene, 15, destination)
    report = record_pendulum_probe(config, tmp_path / "probe")
    assert report.replay.identical and report.restore.identical and report.passed
    record = json.loads((tmp_path / "probe" / "probe.json").read_text())
    assert record["status"] == "completed"
    assert record["parameters"]["scene"] == asdict(scene)
    assert record["parameters"]["destination"] == destination
    assert record["probe"]["capture_step"] == 15
    assert record["probe"]["capture_time_s"] == 0.0075
    assert record["probe"]["continuation_steps"] == 385
    assert record["results"]["restore"]["sample_count"] == 386
    assert record["backend"]["execution"] == (
        "MuJoCo C" if simulation_device == "cpu" else "MuJoCo Warp"
    )
    for name in ("reference", "replay", "restored"):
        path = tmp_path / "probe" / record["trajectories"][name]["file"]
        assert path.is_file()
        assert (
            len(path.read_text().splitlines())
            == record["trajectories"][name]["sample_count"] + 1
        )


@pytest.mark.parametrize("fault", ["force", "time", "classification", "nonfinite"])
def test_bad_restore_is_visible_in_recorded_probe(
    tmp_path: Path,
    simulation_device: str,
    monkeypatch: pytest.MonkeyPatch,
    fault: str,
) -> None:
    original = pendulum._PendulumScene.restore

    def corrupt(scene: Any, checkpoint: Any) -> None:
        original(scene, checkpoint)
        # Fault a real restored observation, not the physical reference.
        changes = {
            "force": {"tension_n": None},
            "time": {"time_s": 0},
            "classification": {"geometry_state": "slack"},
            "nonfinite": {"tension_n": float("nan")},
        }[fault]
        scene.sample = replace(scene.sample, **changes)

    monkeypatch.setattr(pendulum._PendulumScene, "restore", corrupt)
    config = PendulumProbeConfig(PendulumConfig(device=simulation_device, steps=20), 10)
    output = tmp_path / "probe"
    if fault == "nonfinite":
        with pytest.raises(ValueError, match="Non-finite"):
            record_pendulum_probe(config, output)
    else:
        report = record_pendulum_probe(config, output)
        assert report.replay.identical
        assert not report.restore.identical and not report.passed
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == ("failed" if fault == "nonfinite" else "completed")
    if fault != "nonfinite":
        assert not record["results"]["passed"]


def test_installed_cli_selects_suspension(
    tmp_path: Path, simulation_device: str
) -> None:
    command = (
        [str(Path(sysconfig.get_path("scripts")) / "brics")]
        if os.environ.get("BRICS_EXPECT_INSTALLED") == "1"
        else [sys.executable, "-m", "brics"]
    )
    result = subprocess.run(
        [
            *command,
            "determinism",
            "--scene",
            "pendulum",
            "--device",
            simulation_device,
            "--steps",
            "20",
            "--snapshot-step",
            "1",
            "--output-dir",
            str(tmp_path / "cli"),
        ],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=False,
        timeout=180,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "passed" in result.stdout
    record = json.loads((tmp_path / "cli" / "probe.json").read_text())
    assert record["scenario"] == "pendulum-determinism"
    assert record["results"]["passed"]


def test_probe_validates_config_before_engine() -> None:
    with pytest.raises(TypeError, match="PendulumProbeConfig"):
        run_pendulum_probe(PendulumConfig())  # type: ignore[arg-type]
