"""Check durable run outcomes independently of simulated physics."""

import csv
import hashlib
import json
from pathlib import Path
from typing import Any

import pytest

from brics import recording
from brics.determinism import (
    DeterminismProbeConfig,
    DeterminismProbeReport,
    TrajectoryComparison,
)
from brics.examples.free_fall import (
    FreeFallConfig,
    FreeFallSample,
    SimulationError,
    backend_description,
)


def test_completed_run_records_parameters_versions_and_csv(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    samples = [FreeFallSample(0.0, 2.5, -1.5)]
    monkeypatch.setattr(recording, "simulate_free_fall", lambda **kwargs: samples)
    monkeypatch.setattr(recording, "_device_details", lambda device: {"alias": device})
    output = tmp_path / "run"
    config = FreeFallConfig(initial_height_m=2.5, initial_velocity_z_m_s=-1.5, steps=0)
    recording.record_free_fall(config, output)

    record = json.loads((output / "run.json").read_text())
    assert record["schema_version"] == 1
    assert record["status"] == "completed"
    assert record["parameters"]["initial_height_m"] == 2.5
    assert record["parameters"]["steps"] == 0
    assert record["backend"]["solver"] == "SolverSemiImplicit"
    assert record["environment"]["packages"]["pytest"]
    assert record["environment"]["python"]
    assert len(record["code_sha256"]) == 64
    assert record["trajectory"]["sample_count"] == 1
    assert (
        record["trajectory"]["sha256"]
        == hashlib.sha256((output / "trajectory.csv").read_bytes()).hexdigest()
    )
    with (output / "trajectory.csv").open(newline="") as stream:
        assert list(csv.DictReader(stream)) == [
            {"time_s": "0.0", "height_m": "2.5", "velocity_z_m_s": "-1.5"}
        ]


@pytest.mark.parametrize("failure", [SimulationError("Overflow"), KeyError("backend")])
def test_failure_is_recorded_and_original_exception_propagates(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, failure: Exception
) -> None:
    def fail(**kwargs: object) -> list[FreeFallSample]:
        raise failure

    monkeypatch.setattr(recording, "simulate_free_fall", fail)
    output = tmp_path / "failed"
    with pytest.raises(type(failure)) as error:
        recording.record_free_fall(FreeFallConfig(), output)
    assert error.value is failure
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed"
    assert record["error"]["type"] == type(failure).__name__
    assert record["error"]["message"] == str(failure)
    assert "trajectory" not in record
    assert not (output / "trajectory.csv").exists()


def test_records_persist_the_scene_declared_backend(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The backend block must come from the scene module that builds the model,
    # so a future scene cannot silently inherit another scene's provenance.
    monkeypatch.setattr(
        recording,
        "simulate_free_fall",
        lambda **kwargs: [FreeFallSample(0.0, 1.0, 0.0)],
    )
    exact = TrajectoryComparison(
        sample_count=41,
        max_abs_height_difference_m=0.0,
        max_abs_velocity_difference_m_s=0.0,
    )
    monkeypatch.setattr(
        recording,
        "run_determinism_probe",
        lambda config: DeterminismProbeReport(replay=exact, restore=exact, passed=True),
    )
    monkeypatch.setattr(recording, "_device_details", lambda device: {"alias": device})

    recording.record_free_fall(FreeFallConfig(steps=0), tmp_path / "run")
    recording.record_determinism_probe(DeterminismProbeConfig(), tmp_path / "probe")

    for name in ("run/run.json", "probe/probe.json"):
        record = json.loads((tmp_path / name).read_text())
        assert record["backend"] == backend_description(), name


def test_backend_description_returns_equal_independent_copies() -> None:
    first = backend_description()
    second = backend_description()
    assert first == second
    assert first is not second
    first["solver"] = "mutated"
    assert backend_description()["solver"] == "SolverSemiImplicit"


def test_existing_output_is_not_overwritten(tmp_path: Path) -> None:
    existing = tmp_path / "run.json"
    existing.write_text("previous experiment")
    with pytest.raises(FileExistsError, match="already exists"):
        recording.record_free_fall(FreeFallConfig(), tmp_path)
    assert existing.read_text() == "previous experiment"


def test_output_failure_cannot_publish_completed_record(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        recording,
        "simulate_free_fall",
        lambda **kwargs: [FreeFallSample(0.0, 1.0, 0.0)],
    )
    monkeypatch.setattr(recording, "_device_details", lambda device: {"alias": device})
    original_write = recording._write_record

    def fail_completion(path: Path, record: dict[str, Any]) -> None:
        if record["status"] == "completed":
            raise OSError("Disk write failed")
        original_write(path, record)

    monkeypatch.setattr(recording, "_write_record", fail_completion)
    output = tmp_path / "run"
    with pytest.raises(OSError, match="Disk write failed"):
        recording.record_free_fall(FreeFallConfig(steps=0), output)
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed"
    assert "trajectory" not in record


def test_recording_failure_does_not_hide_original_simulation_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    failure = SimulationError("Solver overflow")

    def fail_simulation(**kwargs: object) -> list[FreeFallSample]:
        raise failure

    original_write = recording._write_record

    def fail_error_record(path: Path, record: dict[str, Any]) -> None:
        if record["status"] == "failed":
            raise OSError("Disk full")
        original_write(path, record)

    monkeypatch.setattr(recording, "simulate_free_fall", fail_simulation)
    monkeypatch.setattr(recording, "_write_record", fail_error_record)
    output = tmp_path / "run"
    with pytest.raises(SimulationError) as error:
        recording.record_free_fall(FreeFallConfig(), output)
    assert error.value is failure
    assert "Disk full" in " ".join(error.value.__notes__)
    assert json.loads((output / "run.json").read_text())["status"] == "running"


def test_free_fall_rejects_wrong_config_before_creating_output(tmp_path: Path) -> None:
    output = tmp_path / "invalid"
    with pytest.raises(TypeError, match="FreeFallConfig"):
        recording.record_free_fall(DeterminismProbeConfig(), output)  # type: ignore[arg-type]
    assert not output.exists()


def test_unserialisable_device_does_not_mask_a_trajectory_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    failure = OSError("trajectory unavailable")

    def fail_csv(*args: Any) -> None:
        raise failure

    monkeypatch.setattr(
        recording, "simulate_free_fall", lambda **kwargs: [FreeFallSample(0, 1, 0)]
    )
    monkeypatch.setattr(recording, "_device_details", lambda _: {"alias": object()})
    monkeypatch.setattr(recording.csv, "writer", fail_csv)
    output = tmp_path / "unserialisable"
    with pytest.raises(OSError) as caught:
        recording.record_free_fall(FreeFallConfig(steps=0), output)
    assert caught.value is failure
    assert "TypeError" in failure.__notes__[0]
    record = json.loads((output / "run.json").read_text())
    assert record["scenario"] == "free-fall" and record["status"] == "failed"
    assert record["error"] == {"type": "OSError", "message": str(failure)}
    assert "trajectory" not in record
