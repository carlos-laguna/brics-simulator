"""Wind CLI, raw records, optional imports and preserved failure lifecycle."""

import builtins
import csv
import json
import os
import subprocess
import sys
import sysconfig
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from brics import cli, recording
from brics.examples.actuation import ActuationConfig
from brics.examples.free_fall import SimulationError
from brics.examples.wind import WindConfig, simulate_wind
from brics.wind_probe import WindProbeConfig


@pytest.mark.parametrize("probe", [False, True])
def test_wrong_configs_and_existing_outputs_do_not_start_wind(
    tmp_path: Path, probe: bool
) -> None:
    function = recording.record_wind_probe if probe else recording.record_wind
    with pytest.raises(TypeError):
        function(None, tmp_path / "invalid")
    assert not (tmp_path / "invalid").exists()
    with pytest.raises(FileExistsError):
        function(WindProbeConfig() if probe else WindConfig(), tmp_path)


@pytest.mark.parametrize("missing", ["newton", "warp", "mujoco", "mujoco_warp"])
def test_missing_dependency_has_install_hint_and_help_stays_engine_free(
    monkeypatch: pytest.MonkeyPatch, missing: str
) -> None:
    original = builtins.__import__

    def load(name: str, *args: Any, **kwargs: Any) -> Any:
        if name == missing:
            raise ModuleNotFoundError(name, name=name)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", load)
    with pytest.raises(SystemExit) as caught:
        cli.main(["wind", "--help"])
    assert caught.value.code == 0
    with pytest.raises(SimulationError, match=r"brics\[newton\]"):
        simulate_wind(WindConfig(ActuationConfig(steps=0)))


@pytest.mark.parametrize(
    "arguments",
    [
        ["wind", "--force-x-world-n", ".3"],
        ["wind", "--force-x-world-n", "nan"],
        ["wind", "--gust-start-step", "7"],
        [
            "wind",
            "--gust-start-step",
            "1.5",
            "--gust-duration-steps",
            "3",
            "--gust-increment-x-world-n",
            ".1",
        ],
        [
            "wind",
            "--steps",
            "20",
            "--gust-start-step",
            "7",
            "--gust-duration-steps",
            "14",
            "--gust-increment-x-world-n",
            "-.1",
        ],
        ["wind", "--time-step-s", ".004"],
        ["wind", "--initial-angle-rad", ".05"],
        ["determinism", "--scene", "wind", "--tolerance", ".01"],
        ["determinism", "--scene", "wind", "--mass-kg", "2"],
        ["determinism", "--scene", "actuation", "--force-x-world-n", ".1"],
    ],
)
def test_invalid_wind_cli_fails_before_engine_and_output(
    tmp_path: Path, arguments: list[str]
) -> None:
    with pytest.raises(SystemExit) as caught:
        cli.main([*arguments, "--output-dir", str(tmp_path / "invalid")])
    assert caught.value.code == 2 and not (tmp_path / "invalid").exists()


@pytest.mark.parametrize("probe", [False, True])
def test_original_runtime_and_output_failures_are_preserved(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, probe: bool
) -> None:
    error = RuntimeError("unexpected native failure")

    def fail(*args: Any, **kwargs: Any) -> Any:
        raise error

    monkeypatch.setattr(recording, "run_wind_probe" if probe else "simulate_wind", fail)
    function = recording.record_wind_probe if probe else recording.record_wind
    output = tmp_path / "failed"
    with pytest.raises(RuntimeError) as caught:
        function(WindProbeConfig() if probe else WindConfig(), output)
    assert caught.value is error
    record = json.loads((output / ("probe.json" if probe else "run.json")).read_text())
    assert record["status"] == "failed" and record["error"]["message"] == str(error)


@pytest.mark.parametrize("probe", [False, True])
def test_installed_wind_cli_records_native_force_gust_timing_and_restored_suffix(
    simulation_device: str, tmp_path: Path, probe: bool
) -> None:
    command = (
        [str(Path(sysconfig.get_path("scripts")) / "brics")]
        if os.environ.get("BRICS_EXPECT_INSTALLED") == "1"
        else [sys.executable, "-m", "brics"]
    )
    args = (
        [
            "determinism",
            "--scene",
            "wind",
            "--snapshot-step",
            "19",
            "--destination",
            "divergent",
        ]
        if probe
        else ["wind"]
    )
    output = tmp_path / "actual"
    result = subprocess.run(
        [
            *command,
            *args,
            "--steps",
            "40",
            "--force-x-world-n",
            "0",
            "--gust-start-step",
            "7",
            "--gust-duration-steps",
            "13",
            "--gust-increment-x-world-n",
            ".2",
            "--sequence",
            "lower-limit",
            "--device",
            simulation_device,
            "--output-dir",
            str(output),
        ],
        capture_output=True,
        text=True,
        check=False,
        timeout=90,
    )
    assert result.returncode == 0, result.stderr
    record = json.loads((output / ("probe.json" if probe else "run.json")).read_text())
    assert (
        record["status"] == "completed"
        and record["backend"]["wind_body"] == "payload only"
    )
    assert record["backend"]["wind_bounds_policy"].startswith("reject")
    rows = list(
        csv.DictReader(
            (output / ("reference.csv" if probe else "trajectory.csv")).open()
        )
    )
    assert len(rows) == 41
    assert rows[0]["native_wind_force_x_world_n"] == rows[0]["wind_time_s"] == ""
    for k, row in enumerate(rows[1:]):
        assert float(row["time_s"]) == (k + 1) * 0.002
        assert (
            float(row["wind_time_s"])
            == float(row["native_wind_time_s"])
            == float(row["application_point_time_s"])
            == k * 0.002
        )
        assert float(row["native_wind_force_x_world_n"]) == pytest.approx(
            0.2 if 7 <= k < 20 else 0, abs=2e-8, rel=0
        )
        assert float(row["native_wind_torque_z_world_n_m"]) == 0
    if probe:
        assert (
            record["results"]["replay"]["identical"]
            and record["results"]["restore"]["identical"]
        )
        assert list(csv.DictReader((output / "restored.csv").open())) == rows[19:]
        assert (
            record["checkpoint"]["divergent_history"]["baseline_force_x_world_n"] != 0
        )


@pytest.mark.parametrize("fault", ["wind", "force-time", "nonfinite"])
def test_corrupt_actual_restored_observation_separates_mismatch_and_failure(
    simulation_device: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    from brics.examples.wind import _WindScene

    original = _WindScene.restore_wind

    def corrupt(self: Any, snapshot: Any) -> None:
        original(self, snapshot)
        self.wind_sample = replace(
            self.wind_sample,
            **(
                {"native_wind_force_world_n": (0, 0, 0)}
                if fault == "wind"
                else {"native_wind_time_s": 0}
                if fault == "force-time"
                else {"native_wind_force_world_n": (float("nan"), 0, 0)}
            ),
        )

    monkeypatch.setattr(_WindScene, "restore_wind", corrupt)
    config = WindProbeConfig(
        WindConfig(ActuationConfig(device=simulation_device, steps=40), 0.2), 20
    )
    output = tmp_path / "corrupt"
    if fault == "nonfinite":
        with pytest.raises(ValueError, match="Non-finite"):
            recording.record_wind_probe(config, output)
    else:
        report = recording.record_wind_probe(config, output)
        assert (
            report.replay.identical
            and not report.restore.identical
            and not report.passed
        )
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == ("failed" if fault == "nonfinite" else "completed")


def test_output_failure_never_publishes_completed_wind(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from tests.test_wind_probe import samples

    monkeypatch.setattr(recording, "simulate_wind", lambda config: samples())
    monkeypatch.setattr(recording, "_device_details", lambda device: {})
    original = recording._write_record

    def fail(path: Path, record: dict[str, Any]) -> None:
        if record["status"] == "completed":
            raise OSError("output failed")
        original(path, record)

    monkeypatch.setattr(recording, "_write_record", fail)
    output = tmp_path / "output-failure"
    with pytest.raises(OSError, match="output failed"):
        recording.record_wind(WindConfig(), output)
    assert json.loads((output / "run.json").read_text())["status"] == "failed"


def test_wind_unavailable_device_does_not_fall_back(simulation_device: str) -> None:
    with pytest.raises(SimulationError, match="unavailable"):
        simulate_wind(WindConfig(ActuationConfig(device="cuda:999999", steps=0)))


@pytest.mark.parametrize("angle", [-0.05, 0.05])
def test_zero_wind_divergent_probe_retains_original_initial_angle_envelope(
    simulation_device: str, angle: float
) -> None:
    from brics.wind_probe import run_wind_probe

    config = WindConfig(
        ActuationConfig(device=simulation_device, initial_angle_rad=angle, steps=80)
    )
    report = run_wind_probe(WindProbeConfig(config, 40, "divergent"))
    assert report.passed
    history = report.checkpoint["divergent_history"]
    assert history["baseline_force_x_world_n"] == 0
    assert history["endpoint"]["actuation"]["position_world_m"] != list(
        report.reference_samples[80].actuation.position_world_m
    )
    assert all(
        s.native_wind_force_world_n == (0, 0, 0) for s in report.replay_samples[1:]
    )
