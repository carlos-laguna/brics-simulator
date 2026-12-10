"""Pendulum records retain force availability, timing, provenance and failures."""

import csv
import hashlib
import json
from pathlib import Path
from typing import Any

import pytest

from brics import recording
from brics.examples.free_fall import SimulationError
from brics.examples.pendulum import PendulumConfig, PendulumSample, backend_description


@pytest.fixture
def samples() -> list[PendulumSample]:
    return [
        PendulumSample(
            0,
            0.0,
            (0.0, 0.0, -1.0004),
            (1.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            1.0004,
            None,
            None,
            "extended",
            None,
        ),
        PendulumSample(
            1,
            0.002,
            (0.0, 0.0, -1.00039),
            (1.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.005),
            (0.0, 0.0, 0.0),
            1.00039,
            12.31,
            0.0,
            "extended",
            "loaded",
        ),
    ]


def test_completed_record_preserves_plain_samples_and_native_force_times(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, samples: list[PendulumSample]
) -> None:
    monkeypatch.setattr(recording, "simulate_pendulum", lambda config: samples)
    monkeypatch.setattr(recording, "_device_details", lambda device: {"alias": device})
    output = tmp_path / "pendulum"
    config = PendulumConfig(steps=1, device="cpu", initial_angle_rad=0)
    recording.record_pendulum(config, output)
    record = json.loads((output / "run.json").read_text())
    assert record["schema_version"] == 1
    assert record["scenario"] == "pendulum"
    assert record["status"] == "completed"
    assert record["parameters"]["nominal_length_m"] == 1
    assert record["backend"] == backend_description(config)
    assert record["backend"]["execution"] == "MuJoCo C"
    assert record["trajectory"]["sample_count"] == 2
    assert (
        record["trajectory"]["sha256"]
        == hashlib.sha256((output / "trajectory.csv").read_bytes()).hexdigest()
    )
    assert record["environment"]["device"]["alias"] == "cpu"
    assert record["environment"]["packages"]["pytest"]
    assert len(record["code_sha256"]) == 64
    with (output / "trajectory.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert rows[0]["tension_n"] == ""
    assert rows[0]["tension_time_s"] == ""
    assert rows[0]["loading_state"] == ""
    assert rows[0]["geometry_state"] == "extended"
    assert rows[1]["loading_state"] == "loaded"
    assert record["backend"]["geometry_tolerance_m"] == 1e-6
    assert rows[1]["tension_n"] == "12.31"
    assert rows[1]["tension_time_s"] == "0.0"
    assert rows[1]["time_s"] == "0.002"
    assert rows[1]["position_z_world_m"] == "-1.00039"
    assert rows[1]["rotation_w_world"] == "1.0"
    assert rows[1]["velocity_z_world_m_s"] == "0.005"
    assert rows[1]["angular_velocity_z_world_rad_s"] == "0.0"


@pytest.mark.parametrize(
    "failure", [SimulationError("Non-finite force"), KeyError("backend bug")]
)
def test_failed_simulation_retains_original_exception_and_no_trajectory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, failure: Exception
) -> None:
    def fail(config: PendulumConfig) -> list[PendulumSample]:
        raise failure

    monkeypatch.setattr(recording, "simulate_pendulum", fail)
    output = tmp_path / "failed"
    with pytest.raises(type(failure)) as caught:
        recording.record_pendulum(PendulumConfig(), output)
    assert caught.value is failure
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed"
    assert record["error"]["message"] == str(failure)
    assert "trajectory" not in record
    assert not (output / "trajectory.csv").exists()


def test_existing_output_is_never_overwritten(tmp_path: Path) -> None:
    previous = tmp_path / "run.json"
    previous.write_text("previous run")
    with pytest.raises(FileExistsError, match="already exists"):
        recording.record_pendulum(PendulumConfig(), tmp_path)
    assert previous.read_text() == "previous run"


def test_failed_output_cannot_publish_completed_record(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, samples: list[PendulumSample]
) -> None:
    monkeypatch.setattr(recording, "simulate_pendulum", lambda config: samples)
    monkeypatch.setattr(recording, "_device_details", lambda device: {})
    original = recording._write_record

    def fail_completion(path: Path, record: dict[str, Any]) -> None:
        if record["status"] == "completed":
            raise OSError("Disk full")
        original(path, record)

    monkeypatch.setattr(recording, "_write_record", fail_completion)
    output = tmp_path / "failed"
    with pytest.raises(OSError, match="Disk full"):
        recording.record_pendulum(PendulumConfig(), output)
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed"
    assert "trajectory" not in record


def test_backend_description_returns_independent_copies() -> None:
    config = PendulumConfig(device="cuda:0")
    first = backend_description(config)
    first["solreflimit"][0] = 123
    assert backend_description(config)["solreflimit"] == [0.02, 1.0]
    assert backend_description(config)["execution"] == "MuJoCo Warp"


def test_zero_force_and_slack_are_retained_as_independent_record_fields(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, samples: list[PendulumSample]
) -> None:
    from dataclasses import replace

    samples[1] = replace(
        samples[1], tension_n=0.0, geometry_state="extended", loading_state="unloaded"
    )
    monkeypatch.setattr(recording, "simulate_pendulum", lambda config: samples)
    monkeypatch.setattr(recording, "_device_details", lambda device: {})
    output = tmp_path / "unloaded"
    config = PendulumConfig(
        initial_radial_velocity_m_s=-0.08, time_step_s=0.0005, steps=1
    )
    recording.record_pendulum(config, output)
    record = json.loads((output / "run.json").read_text())
    assert record["parameters"]["initial_radial_velocity_m_s"] == -0.08
    with (output / "trajectory.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert rows[1]["tension_n"] == "0.0"
    assert rows[1]["loading_state"] == "unloaded"
    assert rows[1]["geometry_state"] == "extended"
