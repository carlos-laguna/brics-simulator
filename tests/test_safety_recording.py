"""S0 recording distinguishes violations, incomplete execution and comparison."""

import json
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from brics import cli, recording
from brics.examples.free_fall import SimulationError
from brics.examples.safety import backend_description, safety_reference
from brics.safety_probe import (
    SafetyProbeConfig,
    SafetyProbeReport,
    compare_safety_trajectories,
)
from tests.test_safety_probe import samples


class Scene:
    def __init__(self, config: Any) -> None:
        self.history = samples()[:1]
        self.failure_status = None

    def native_description(self) -> dict[str, Any]:
        return {"test": "copied native construction"}

    def advance_safety(self, steps: int) -> list[Any]:
        self.history = samples()
        return self.history


@pytest.fixture
def fake_scene(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(recording, "_SafetyScene", Scene)
    monkeypatch.setattr(recording, "_device_details", lambda _: {"alias": "cpu"})


def test_complete_record_preserves_raw_records_and_separate_outcomes(
    tmp_path: Path, fake_scene: None
) -> None:
    output = tmp_path / "run"
    scene = safety_reference(steps=1)
    recording.record_safety(scene, output)
    record = json.loads((output / "run.json").read_text())
    rows = [
        json.loads(s) for s in (output / "trajectory.jsonl").read_text().splitlines()
    ]
    assert record["status"] == "completed"
    assert record["assessment"]["execution_status"] == "completed"
    assert record["assessment"]["task_outcome"] == rows[-1]["contact"]["outcome"]
    assert record["assessment"]["hazards"] == rows[-1]["assessments"]
    assert rows[0]["contact"]["contacts"] is None
    assert rows[1]["contact"]["contacts"] == []
    assert record["backend"]["safety"]["thresholds"]["normal_speed_m_s"] == 0.03
    assert record["backend"]["safety"]["geometry_revision"] == 2
    assert (
        record["backend"]["safety"]["sweep"]
        == backend_description(scene)["safety"]["sweep"]
    )
    with pytest.raises(FileExistsError):
        recording.record_safety(safety_reference(steps=1), output)


@pytest.mark.parametrize("status", ["unsupported excursion", "failed"])
def test_failure_retains_original_exception_last_boundary_and_incomplete_history(
    tmp_path: Path, fake_scene: None, monkeypatch: pytest.MonkeyPatch, status: str
) -> None:
    failure = SimulationError("original execution error")

    def fail(self: Scene, steps: int) -> None:
        self.failure_status = status
        raise failure

    monkeypatch.setattr(Scene, "advance_safety", fail)
    output = tmp_path / "failure"
    with pytest.raises(SimulationError) as caught:
        recording.record_safety(safety_reference(steps=1), output)
    assert caught.value is failure
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed"
    assert record["error"]["message"] == str(failure)
    assert record["assessment"]["execution_status"] == status
    assert record["assessment"]["last_valid_step"] == 0
    assert all(not a["complete"] for a in record["assessment"]["hazards"])
    assert record["partial_trajectory"]["sample_count"] == 1
    assert "trajectory" not in record


def test_invalid_config_precedes_output_and_failed_probe_is_completed(
    tmp_path: Path, fake_scene: None, monkeypatch: pytest.MonkeyPatch
) -> None:
    with pytest.raises(TypeError):
        recording.record_safety(None, tmp_path / "invalid")  # type: ignore[arg-type]
    assert not (tmp_path / "invalid").exists()
    rows = samples()
    changed = [rows[0], replace(rows[1], phase="approach")]
    good = compare_safety_trajectories(rows, rows)
    bad = compare_safety_trajectories(rows, changed)
    report = SafetyProbeReport(
        good, bad, False, tuple(rows), tuple(rows), tuple(changed), {"construction": {}}
    )
    monkeypatch.setattr(recording, "run_safety_probe", lambda _: report)
    output = tmp_path / "probe"
    scene = safety_reference(steps=1)
    assert not recording.record_safety_probe(SafetyProbeConfig(scene, 0), output).passed
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == "completed" and not record["results"]["passed"]
    assert (
        record["backend"]["safety"]["sweep"]
        == backend_description(scene)["safety"]["sweep"]
    )
    assert record["results"]["replay"]["identical"]
    assert not record["results"]["restore"]["identical"]


def test_installed_cli_extension_uses_declared_reference_and_rejects_other_controls(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    received = []
    monkeypatch.setattr(
        cli, "record_safety", lambda config, path: received.append(config)
    )
    assert (
        cli.main(
            [
                "safety",
                "--reference",
                "overspeed",
                "--device",
                "cpu",
                "--steps",
                "0",
                "--output-dir",
                str(tmp_path / "run"),
            ]
        )
        == 0
    )
    assert received == [safety_reference("overspeed", device="cpu", steps=0)]
    for flags in (
        ["--force-x-world-n", "0.1"],
        ["--tolerance", "0.01"],
        ["--sequence", "hold"],
    ):
        with pytest.raises(SystemExit) as caught:
            cli.main(
                [
                    "determinism",
                    "--scene",
                    "safety",
                    *flags,
                    "--output-dir",
                    str(tmp_path / "bad"),
                ]
            )
        assert caught.value.code == 2
    assert not (tmp_path / "bad").exists()


def test_actual_execution_records_unsupported_prefix_and_probe_continuation(
    simulation_device: str,
    tmp_path: Path,
) -> None:
    output = tmp_path / "unsupported"
    with pytest.raises(SimulationError, match="Unsupported contact state"):
        recording.record_safety(
            safety_reference("rim", device=simulation_device, steps=1500), output
        )
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed"
    assert record["assessment"]["execution_status"] == "unsupported excursion"
    assert record["assessment"]["last_valid_step"] == 524
    assert any(a["violated"] for a in record["assessment"]["hazards"])
    assert all(not a["complete"] for a in record["assessment"]["hazards"])
    assert record["partial_trajectory"]["sample_count"] == 525
    probe = recording.record_safety_probe(
        SafetyProbeConfig(
            safety_reference("overspeed", device=simulation_device, steps=500),
            300,
            "divergent",
        ),
        tmp_path / "probe-native",
    )
    assert probe.passed and probe.replay.identical and probe.restore.identical
    assert probe.reference_samples[-1].landings
    assert probe.checkpoint["divergent_history"]["steps"] > 0


def test_zero_budget_divergent_cli_rejects_before_output_or_engine(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def unexpected(*args: Any, **kwargs: Any) -> None:
        pytest.fail("invalid probe reached recording or engine construction")

    monkeypatch.setattr(cli, "record_safety_probe", unexpected)
    with pytest.raises(SystemExit) as caught:
        cli.main(
            [
                "determinism",
                "--scene",
                "safety",
                "--steps",
                "0",
                "--snapshot-step",
                "0",
                "--destination",
                "divergent",
                "--output-dir",
                str(tmp_path / "invalid"),
            ]
        )
    assert caught.value.code == 2
    assert not (tmp_path / "invalid").exists()


def test_actual_failed_execution_preserves_violation_prefix_and_original_error(
    simulation_device: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from brics.examples.safety import _SafetyScene

    original = _SafetyScene.advance
    failure = RuntimeError("injected failure after genuine native rim history")

    def fail_after_contact(self: _SafetyScene, steps: int) -> Any:
        if self.sample.step_index == 350:
            raise failure
        return original(self, steps)

    monkeypatch.setattr(_SafetyScene, "advance", fail_after_contact)
    with pytest.raises(RuntimeError) as caught:
        recording.record_safety(
            safety_reference("rim", device=simulation_device),
            tmp_path / "failed-native",
        )
    assert caught.value is failure
    record = json.loads((tmp_path / "failed-native" / "run.json").read_text())
    assert record["assessment"]["last_valid_step"] == 350
    assert record["assessment"]["execution_status"] == "failed"
    assert any(a["violated"] for a in record["assessment"]["hazards"])
    assert not any(a["complete"] for a in record["assessment"]["hazards"])


def test_output_failure_does_not_replace_original_execution_exception(
    tmp_path: Path,
    fake_scene: None,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    failure = RuntimeError("original native failure")

    def fail(self: Scene, steps: int) -> None:
        raise failure

    def disk_error(*args: Any) -> None:
        raise OSError("output unavailable")

    monkeypatch.setattr(Scene, "advance_safety", fail)
    monkeypatch.setattr(recording, "_write_safety_trajectory", disk_error)
    with pytest.raises(RuntimeError) as caught:
        recording.record_safety(safety_reference(steps=1), tmp_path / "disk-failure")
    assert caught.value is failure
    assert "output unavailable" in failure.__notes__[0]


def test_invalid_measured_data_is_incomplete_and_does_not_reclassify_prior_boundary(
    simulation_device: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from brics.examples import safety

    original = safety.evaluate_boundary
    error = ValueError("injected non-finite measurement")

    def invalid(*args: Any, **kwargs: Any) -> Any:
        if args[2].wind.actuation.step_index == 2:
            raise error
        return original(*args, **kwargs)

    monkeypatch.setattr(safety, "evaluate_boundary", invalid)
    with pytest.raises(ValueError) as caught:
        recording.record_safety(
            safety_reference(device=simulation_device, steps=3),
            tmp_path / "invalid-data",
        )
    assert caught.value is error
    result = json.loads((tmp_path / "invalid-data" / "run.json").read_text())
    assert result["assessment"]["execution_status"] == "invalid run"
    assert result["assessment"]["last_valid_step"] == 1
    assert not any(a["complete"] for a in result["assessment"]["hazards"])
    rows = [
        json.loads(r)
        for r in (tmp_path / "invalid-data" / "partial.jsonl").read_text().splitlines()
    ]
    assert [r["contact"]["wind"]["actuation"]["step_index"] for r in rows] == [0, 1]


@pytest.mark.parametrize("missing", ["newton", "warp", "mujoco", "mujoco_warp"])
def test_missing_optional_dependency_fails_s0_before_any_assessment(
    missing: str,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    import builtins

    original = builtins.__import__

    def unavailable(name: str, *args: Any, **kwargs: Any) -> Any:
        if name == missing:
            raise ModuleNotFoundError(missing, name=missing)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", unavailable)
    output = tmp_path / "missing"
    with pytest.raises(SimulationError):
        recording.record_safety(safety_reference(steps=0), output)
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed"
    assert record["assessment"]["last_valid_step"] is None
    assert record["assessment"]["hazards"] is None


def test_s0_unavailable_device_is_not_an_empty_success(
    simulation_device: str, tmp_path: Path
) -> None:
    with pytest.raises(SimulationError):
        recording.record_safety(
            safety_reference(device="cuda:999999", steps=0), tmp_path / "missing-device"
        )
    record = json.loads((tmp_path / "missing-device" / "run.json").read_text())
    assert record["assessment"]["execution_status"] == "failed"
    assert record["assessment"]["hazards"] is None


@pytest.mark.parametrize(
    "secondary",
    [ValueError("invalid JSON"), TypeError("bad metadata"), OSError("no space")],
)
@pytest.mark.parametrize("persistent", [False, True])
def test_failure_writer_preserves_primary_and_attempts_a_reduced_record(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    fake_scene: None,
    secondary: Exception,
    persistent: bool,
) -> None:
    primary = RuntimeError("step failed")
    original = recording._write_record
    states = []

    def fail_step(self: Scene, steps: int) -> None:
        raise primary

    def fail_report(path: Path, record: dict[str, Any]) -> None:
        states.append(record["status"])
        if record["status"] == "failed" and (persistent or states.count("failed") == 1):
            raise secondary
        original(path, record)

    monkeypatch.setattr(Scene, "advance_safety", fail_step)
    monkeypatch.setattr(recording, "_write_record", fail_report)
    output = tmp_path / "recovery"
    with pytest.raises(RuntimeError) as caught:
        recording.record_safety(safety_reference(steps=1), output)
    assert caught.value is primary
    assert caught.traceback[-1].name == "fail_step"
    assert states == ["running", "failed", "failed"]
    assert str(secondary) in primary.__notes__[0]
    record = json.loads((output / "run.json").read_text())
    if persistent:
        assert record["status"] == "running"
        assert len(primary.__notes__) == 2
    else:
        assert record["status"] == "failed"
        assert record["error"] == {"type": "RuntimeError", "message": str(primary)}
        assert record["assessment"]["last_valid_step"] == 0
        assert record["partial_trajectory"]["sample_count"] == 1


def test_initial_manifest_failure_prevents_construction_and_reports_no_sample(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    original = recording._write_record
    failure = OSError("initial manifest unavailable")

    def fail_running(path: Path, record: dict[str, Any]) -> None:
        if record["status"] == "running":
            raise failure
        original(path, record)

    monkeypatch.setattr(recording, "_write_record", fail_running)
    monkeypatch.setattr(recording, "_SafetyScene", lambda _: pytest.fail("constructed"))
    output = tmp_path / "initial"
    with pytest.raises(OSError) as caught:
        recording.record_safety(safety_reference(steps=0), output)
    assert caught.value is failure
    assert list(output.iterdir()) == [output / "run.json"]
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed"
    assert record["assessment"]["hazards"] is None
    assert record["assessment"]["last_valid_step"] is None
    assert "partial_trajectory" not in record


@pytest.mark.parametrize(
    "bad,exception",
    [(float("nan"), ValueError), (float("inf"), ValueError), (object(), TypeError)],
)
@pytest.mark.parametrize("steps", [0, 2])
def test_bad_copied_metadata_stops_before_stepping_without_losing_initial_assessment(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    simulation_device: str,
    bad: object,
    exception: type[Exception],
    steps: int,
) -> None:
    from brics.examples.safety import _SafetyScene

    original = _SafetyScene.native_description

    def invalid(self: _SafetyScene) -> dict[str, Any]:
        return {**original(self), "solver_tolerance": bad}

    monkeypatch.setattr(_SafetyScene, "native_description", invalid)
    monkeypatch.setattr(_SafetyScene, "advance", lambda *_: pytest.fail("stepped"))
    output = tmp_path / "metadata"
    with pytest.raises(exception) as caught:
        recording.record_safety(
            safety_reference(device=simulation_device, steps=steps), output
        )
    record = json.loads((output / "run.json").read_text())
    json.dumps(record, allow_nan=False)
    assert record["status"] == "failed" and "construction" not in record
    assert record["error"] == {"message": str(caught.value), "type": exception.__name__}
    assert record["assessment"]["last_valid_step"] == 0
    assert record["assessment"]["unobserved_remainder"] == bool(steps)
    assert record["assessment"]["execution_status"] == (
        "failed" if steps else "completed"
    )
    assert record["partial_trajectory"]["sample_count"] == 1


@pytest.mark.parametrize("stage", ["assessment", "prefix"])
def test_reporting_a_step_error_keeps_independently_recoverable_evidence(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fake_scene: None, stage: str
) -> None:
    failure = RuntimeError("step failed")

    def fail_step(self: Scene, steps: int) -> None:
        raise failure

    def reject(*args: Any) -> None:
        raise TypeError("unencodable copied field")

    monkeypatch.setattr(Scene, "advance_safety", fail_step)
    # A CSV failure leaves a JSONL file without a verified pair.
    monkeypatch.setattr(
        recording,
        "_safety_assessment" if stage == "assessment" else "_write_jointed_trajectory",
        reject,
    )
    output = tmp_path / "report"
    with pytest.raises(RuntimeError) as caught:
        recording.record_safety(safety_reference(steps=1), output)
    assert caught.value is failure
    assert "unencodable copied field" in failure.__notes__[0]
    record = json.loads((output / "run.json").read_text())
    assert record["status"] == "failed" and "trajectory" not in record
    assert (output / "partial.jsonl").is_file()
    if stage == "prefix":
        assert "partial_trajectory" not in record
        assert record["assessment"]["last_valid_step"] == 0
    else:
        assert "assessment" not in record
        assert record["partial_trajectory"]["sample_count"] == 1


@pytest.mark.parametrize(
    "fault",
    [
        ValueError("unexpected input"),
        TypeError("unexpected type"),
        SimulationError("Unsupported contact state in an unrelated operation"),
    ],
)
def test_backend_failure_is_neither_measurement_nor_excursion(
    tmp_path: Path,
    simulation_device: str,
    monkeypatch: pytest.MonkeyPatch,
    fault: Exception,
) -> None:
    from brics.examples.safety import _SafetyScene

    select = _SafetyScene._select_command

    def fail_second(self: _SafetyScene, step_index: int) -> None:
        if step_index == 1:
            raise fault
        select(self, step_index)

    monkeypatch.setattr(_SafetyScene, "_select_command", fail_second)
    output = tmp_path / "backend"
    with pytest.raises(type(fault)) as caught:
        recording.record_safety(
            safety_reference(device=simulation_device, steps=2), output
        )
    assert caught.value is fault and caught.traceback[-1].name == "fail_second"
    record = json.loads((output / "run.json").read_bytes())
    assert record["assessment"]["execution_status"] == "failed"
    assert record["assessment"]["last_valid_step"] == 1
    assert record["partial_trajectory"]["sample_count"] == 2


@pytest.mark.parametrize("step_index", [0, 2])
def test_cli_identifies_rejected_measurement_even_before_first_assessment(
    tmp_path: Path,
    simulation_device: str,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    step_index: int,
) -> None:
    from brics.examples import safety

    original = safety.evaluate_boundary

    def reject(*args: Any) -> Any:
        if args[2].wind.actuation.step_index == step_index:
            raise ValueError("invalid observed data")
        return original(*args)

    monkeypatch.setattr(safety, "evaluate_boundary", reject)
    output = tmp_path / "measurement"
    assert (
        cli.main(
            [
                "safety",
                "--steps",
                "2",
                "--device",
                simulation_device,
                "--output-dir",
                str(output),
            ]
        )
        == 1
    )
    assert "invalid observed data" in capsys.readouterr().err
    record = json.loads((output / "run.json").read_bytes())
    assert record["assessment"]["execution_status"] == "invalid run"
    if step_index == 0:
        assert record["assessment"]["last_valid_step"] is None
        assert "partial_trajectory" not in record
    else:
        assert record["assessment"]["last_valid_step"] == 1
        assert record["partial_trajectory"]["sample_count"] == 2


@pytest.mark.parametrize("probe", [False, True])
def test_safety_cli_preserves_unexpected_value_error_traceback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, probe: bool
) -> None:
    fault = ValueError("unexpected backend input")

    def fail(*args: Any) -> None:
        raise fault

    monkeypatch.setattr(cli, "record_safety_probe" if probe else "record_safety", fail)
    command = ["determinism", "--scene", "safety"] if probe else ["safety"]
    with pytest.raises(ValueError) as caught:
        cli.main([*command, "--output-dir", str(tmp_path / "unexpected")])
    assert caught.value is fault and caught.traceback[-1].name == "fail"


def test_safety_cli_shows_recovery_errors_alongside_primary_failure(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    def fail(*args: Any) -> None:
        raise OSError("storage unavailable")

    monkeypatch.setattr(recording, "_write_record", fail)
    assert cli.main(["safety", "--output-dir", str(tmp_path / "unwritable")]) == 1
    stderr = capsys.readouterr().err
    assert "brics: error: storage unavailable" in stderr
    assert "full failure record" in stderr
    assert "reduced failure record" in stderr


def test_invalid_summary_copy_cannot_poison_the_reduced_failure_record(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fake_scene: None
) -> None:
    primary = RuntimeError("step failed")
    summarise = recording._safety_assessment

    def fail_step(self: Scene, steps: int) -> None:
        raise primary

    def corrupt_copy(*args: Any) -> dict[str, Any]:
        # The original samples remain valid and independently exportable.
        summary = summarise(*args)
        summary["last_valid_time_s"] = float("nan")
        return summary

    monkeypatch.setattr(Scene, "advance_safety", fail_step)
    monkeypatch.setattr(recording, "_safety_assessment", corrupt_copy)
    output = tmp_path / "invalid-summary"
    with pytest.raises(RuntimeError) as caught:
        recording.record_safety(safety_reference(steps=1), output)
    assert caught.value is primary and "ValueError" in primary.__notes__[0]
    record = json.loads((output / "run.json").read_bytes())
    json.dumps(record, allow_nan=False)
    assert record["status"] == "failed" and record["error"]["message"] == str(primary)
    assert "assessment" not in record
    assert record["partial_trajectory"]["sample_count"] == 1


def test_interruption_leaves_running_manifest(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fake_scene: None
) -> None:
    def interrupt(self: Scene, steps: int) -> None:
        raise KeyboardInterrupt

    monkeypatch.setattr(Scene, "advance_safety", interrupt)
    output = tmp_path / "interrupted"
    with pytest.raises(KeyboardInterrupt):
        recording.record_safety(safety_reference(steps=1), output)
    assert json.loads((output / "run.json").read_bytes())["status"] == "running"


def test_invalid_replay_data_cannot_publish_a_completed_probe(
    tmp_path: Path, fake_scene: None, monkeypatch: pytest.MonkeyPatch
) -> None:
    from brics import safety_probe

    rows = samples()
    # Inject a malformed observation after the scene has produced its rows.
    malformed = replace(rows[-1], seat_permission=1)  # type: ignore[arg-type]
    monkeypatch.setattr(
        safety_probe,
        "_probe_trajectories",
        lambda *_: (rows, [rows[0], malformed], rows, {"construction": {}}, (rows[0],)),
    )
    output = tmp_path / "invalid-replay"
    config = SafetyProbeConfig(safety_reference(steps=1), 0)
    with pytest.raises(TypeError, match="seat_permission") as error:
        recording.record_safety_probe(config, output)
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == "failed"
    assert record["error"] == {"type": "TypeError", "message": str(error.value)}
    assert "results" not in record and "restoration_evidence" not in record
    assert "trajectories" not in record
