"""Check durable probe records independently of simulated physics."""

import json
from pathlib import Path

import pytest

from brics import recording
from brics.determinism import (
    DeterminismProbeConfig,
    DeterminismProbeReport,
    TrajectoryComparison,
)
from brics.examples.free_fall import FreeFallConfig, SimulationError


def _report(passed: bool) -> DeterminismProbeReport:
    exact = TrajectoryComparison(
        sample_count=41,
        max_abs_height_difference_m=0.0,
        max_abs_velocity_difference_m_s=0.0,
    )
    divergent = TrajectoryComparison(
        sample_count=21,
        max_abs_height_difference_m=1.5e-6,
        max_abs_velocity_difference_m_s=3e-6,
    )
    return DeterminismProbeReport(
        replay=exact, restore=exact if passed else divergent, passed=passed
    )


def test_passed_probe_is_recorded_and_returned(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        recording, "run_determinism_probe", lambda config: _report(passed=True)
    )
    monkeypatch.setattr(recording, "_device_details", lambda device: {"alias": device})
    output = tmp_path / "probe"
    config = DeterminismProbeConfig(steps=40, snapshot_step=20, device="cpu")

    report = recording.record_determinism_probe(config, output)

    assert report.passed
    record = json.loads((output / "probe.json").read_text())
    assert record["schema_version"] == 1
    assert record["scenario"] == "free-fall-determinism"
    assert record["status"] == "completed"
    assert record["parameters"]["snapshot_step"] == 20
    assert record["parameters"]["tolerance"] == 0.0
    assert record["backend"]["solver"] == "SolverSemiImplicit"
    assert record["results"]["passed"] is True
    assert record["results"]["replay"]["identical"] is True
    assert record["results"]["replay"]["sample_count"] == 41
    assert record["results"]["restore"]["max_abs_height_difference_m"] == 0.0
    assert record["environment"]["device"] == {"alias": "cpu"}
    assert len(record["code_sha256"]) == 64


def test_detected_nondeterminism_is_a_completed_record_not_an_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        recording, "run_determinism_probe", lambda config: _report(passed=False)
    )
    monkeypatch.setattr(recording, "_device_details", lambda device: {"alias": device})
    output = tmp_path / "probe"

    report = recording.record_determinism_probe(DeterminismProbeConfig(), output)

    assert not report.passed
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == "completed"
    assert record["results"]["passed"] is False
    assert record["results"]["restore"]["identical"] is False
    assert record["results"]["restore"]["max_abs_height_difference_m"] == 1.5e-6


def test_simulation_failure_is_recorded_and_re_raised(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    failure = SimulationError("Requested device 'cuda:0' is unavailable")

    def fail(config: DeterminismProbeConfig) -> DeterminismProbeReport:
        raise failure

    monkeypatch.setattr(recording, "run_determinism_probe", fail)
    output = tmp_path / "probe"
    with pytest.raises(SimulationError) as error:
        recording.record_determinism_probe(DeterminismProbeConfig(), output)
    assert error.value is failure
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == "failed"
    assert record["error"]["type"] == "SimulationError"
    assert "results" not in record


def test_existing_output_is_not_overwritten(tmp_path: Path) -> None:
    existing = tmp_path / "probe.json"
    existing.write_text("previous probe")
    with pytest.raises(FileExistsError, match="already exists"):
        recording.record_determinism_probe(DeterminismProbeConfig(), tmp_path)
    assert existing.read_text() == "previous probe"


def test_probe_rejects_wrong_config_before_creating_output(tmp_path: Path) -> None:
    output = tmp_path / "invalid"
    with pytest.raises(TypeError, match="DeterminismProbeConfig"):
        recording.record_determinism_probe(FreeFallConfig(steps=0), output)  # type: ignore[arg-type]
    assert not output.exists()
