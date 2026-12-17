"""Failed probe records from controlled calls, real comparisons and actual files."""

import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from brics import recording
from brics._placement_safety import evaluate_boundary
from brics.examples import safety
from brics.safety_probe import SafetyProbeConfig
from tests.test_safety_evaluator import geometry, row


def manifest(output: Path) -> dict[str, Any]:
    record = json.loads((output / "probe.json").read_bytes())
    assert record["status"] == "failed" and "results" not in record
    return record


@pytest.fixture
def seat(monkeypatch: pytest.MonkeyPatch) -> SafetyProbeConfig:
    """Replace native operations only. Assess and retain real fixture boundaries."""
    config = safety.safety_reference(device="cpu", steps=4)

    def initialise(scene: Any, config: Any) -> None:
        scene.config = config.contact.wind.actuation
        scene._usable = True
        scene.sample = row(0).wind.actuation
        scene.safety_sample = evaluate_boundary(config, geometry(), row(0), 0)
        scene.history = [scene.safety_sample]

    def advance(scene: Any, steps: int) -> None:
        assert steps == 1
        i = scene.sample.step_index + 1
        scene.sample = row(i).wind.actuation
        scene.safety_sample = evaluate_boundary(
            config, geometry(), row(i), i * 0.002, scene.safety_sample
        )
        scene.history.append(scene.safety_sample)

    def capture(scene: Any) -> Any:
        state = SimpleNamespace(compatibility="a" * 64)
        servo = SimpleNamespace(_state=state)
        contact = SimpleNamespace(_wind=SimpleNamespace(_servo=servo))
        return SimpleNamespace(sample=scene.safety_sample, _contact=contact)

    def restore(scene: Any, snapshot: Any) -> None:
        scene.sample = snapshot.sample.contact.wind.actuation
        scene.safety_sample = snapshot.sample
        scene.history = [scene.safety_sample]

    cls = safety._SafetyScene
    monkeypatch.setattr(cls, "__init__", initialise)
    monkeypatch.setattr(cls, "advance", advance)
    monkeypatch.setattr(cls, "capture_safety", capture)
    monkeypatch.setattr(cls, "restore_safety", restore)
    monkeypatch.setattr(cls, "native_description", lambda _: {"solver_iterations": 100})
    monkeypatch.setattr(recording, "_device_details", lambda device: {"alias": device})
    return SafetyProbeConfig(config, 1)


@pytest.mark.parametrize("when", ["before", "during", "after"])
def test_reaching_the_requested_row_does_not_prove_capture(
    seat: SafetyProbeConfig, when: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    error = RuntimeError("same failure")
    calls = []
    cls = safety._SafetyScene
    advance = cls.advance
    capture = cls.capture_safety

    def step(scene: Any, steps: int) -> None:
        if scene.sample.step_index == 1:
            raise error
        advance(scene, steps)
        if when == "before":
            raise error

    def checkpoint(scene: Any) -> Any:
        calls.append("enter")
        if when == "during":
            raise error
        result = capture(scene)
        calls.append("return")
        return result

    monkeypatch.setattr(cls, "advance", step)
    monkeypatch.setattr(cls, "capture_safety", checkpoint)
    output = tmp_path / when
    with pytest.raises(RuntimeError) as caught:
        recording.record_safety_probe(seat, output)
    assert caught.value is error
    assert (
        calls == {"before": [], "during": ["enter"], "after": ["enter", "return"]}[when]
    )
    record = manifest(output)
    assert record["parameters"]["snapshot_step"] == 1
    progress = record["progress"]
    assert progress["stage"] == ("capture" if when == "during" else "reference advance")
    assert progress.get("checkpoint_step") == (1 if when == "after" else None)
    assert progress["observations"] == {
        "reference": {"first_step": 0, "last_step": 1, "sample_count": 2}
    }
    assert not progress["report_returned"] and not progress["comparisons"]


def test_export_failure_keeps_returned_report_and_only_finished_pairs(
    seat: SafetyProbeConfig, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    write = recording._write_safety_trajectory
    calls = []
    error = OSError("replay unavailable")

    def export(path: Path, name: str, rows: Any) -> Any:
        calls.append((name, len(rows)))
        if name == "replay":
            raise error
        return write(path, name, rows)

    monkeypatch.setattr(recording, "_write_safety_trajectory", export)
    output = tmp_path / "result"
    with pytest.raises(OSError) as caught:
        recording.record_safety_probe(seat, output)
    assert caught.value is error and calls == [("reference", 5), ("replay", 5)]
    record = manifest(output)
    progress = record["progress"]
    assert progress["stage"] == "export replay"
    assert progress["report_returned"] and progress["comparisons"] == [
        "replay",
        "restore",
    ]
    assert list(record["trajectories"]) == ["reference"]
    pair = record["trajectories"]["reference"]
    for desc, key in [(pair, "path"), (pair["endpoint_csv"], "file")]:
        assert desc["sample_count"] == 5
        assert (
            desc["sha256"]
            == hashlib.sha256((output / desc[key]).read_bytes()).hexdigest()
        )


def test_healthy_probe_has_no_failure_fields(
    seat: SafetyProbeConfig, tmp_path: Path
) -> None:
    output = tmp_path / "complete"
    report = recording.record_safety_probe(seat, output)
    assert report.passed and report.restore.sample_count == 4
    record = json.loads((output / "probe.json").read_bytes())
    assert record["status"] == "completed" and "progress" not in record


@pytest.mark.parametrize(
    ("fault", "stage", "ranges"),
    [
        ("reference", "reference construction", {}),
        ("replay", "replay construction", {"reference": (0, 4)}),
        (
            "destination",
            "destination construction",
            {"reference": (0, 4), "replay": (0, 4)},
        ),
        (
            "restore",
            "restore",
            {"reference": (0, 4), "replay": (0, 4), "destination": (0, 0)},
        ),
        (
            "continuation",
            "restored advance",
            {
                "reference": (0, 4),
                "replay": (0, 4),
                "destination": (0, 0),
                "restored": (1, 1),
            },
        ),
        (
            "measure",
            "restoration evidence",
            {
                "reference": (0, 4),
                "replay": (0, 4),
                "destination": (0, 0),
                "restored": (1, 4),
            },
        ),
    ],
)
def test_independent_roles_and_comparison_returns(
    seat: SafetyProbeConfig,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    fault: str,
    stage: str,
    ranges: dict[str, tuple[int, int]],
) -> None:
    from brics import safety_probe

    cls = safety._SafetyScene
    init = cls.__init__
    roles = iter(("reference", "replay", "destination"))
    error = RuntimeError("same failure")

    def fail(*args: Any, **kwargs: Any) -> None:
        raise error

    def construct(scene: Any, config: Any) -> None:
        if next(roles) == fault:
            raise error
        init(scene, config)

    def restore(scene: Any, snapshot: Any) -> None:
        accept(scene, snapshot)
        scene.advance = fail

    accept = cls.restore_safety
    monkeypatch.setattr(cls, "__init__", construct)
    if fault == "restore":
        monkeypatch.setattr(cls, "restore_safety", fail)
    elif fault == "continuation":
        monkeypatch.setattr(cls, "restore_safety", restore)
    elif fault == "measure":
        monkeypatch.setattr(safety_probe, "_measure_restoration", fail)
    output = tmp_path / fault
    with pytest.raises(RuntimeError) as caught:
        recording.record_safety_probe(seat, output)
    assert caught.value is error
    record = manifest(output)
    assert "restoration_evidence" not in record
    progress = record["progress"]
    assert progress["stage"] == stage
    assert progress["observations"] == {
        role: {"first_step": i, "last_step": j, "sample_count": j - i + 1}
        for role, (i, j) in ranges.items()
    }
    assert progress["comparisons"] == (
        ["replay", "restore"] if fault == "measure" else []
    )
    assert not progress["report_returned"]


@pytest.mark.parametrize(
    "scene", ["free-fall", "pendulum", "actuation", "wind", "contact", "safety"]
)
def test_unavailable_engine_does_not_imply_a_selected_device_or_first_row(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, scene: str
) -> None:
    import builtins

    from brics.cli import main

    original = builtins.__import__

    def missing(name: str, *args: Any, **kwargs: Any) -> Any:
        if name in ("newton", "mujoco"):
            raise ModuleNotFoundError(name=name)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", missing)
    monkeypatch.setattr(
        recording, "_device_details", lambda _: pytest.fail("queried device")
    )
    output = tmp_path / scene
    assert (
        main(
            [
                "determinism",
                "--scene",
                scene,
                "--steps",
                "4",
                "--snapshot-step",
                "1",
                "--output-dir",
                str(output),
            ]
        )
        == 1
    )
    record = manifest(output)
    assert "device" not in record["environment"]
    assert record["progress"] == {
        "stage": "reference simulation"
        if scene == "free-fall"
        else "reference construction",
        "observations": {},
        "comparisons": [],
        "report_returned": False,
    }


@pytest.mark.parametrize(
    ("stop", "stage"),
    [
        (1, "reference simulation"),
        (2, "replay simulation"),
        (3, "restored simulation"),
        (4, "compare replay"),
        (5, "compare restore"),
    ],
)
def test_free_fall_replay_precedes_selection_and_local_restart(
    stop: int, stage: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from brics import determinism
    from brics.examples.free_fall import FreeFallSample

    calls = []

    def simulate(**kwargs: Any) -> list[FreeFallSample]:
        calls.append(kwargs)
        if len(calls) == stop:
            raise RuntimeError("backend")
        origin = 1 if len(calls) == 3 else 0
        result = [
            FreeFallSample(i * 0.01, 1.0 - (i + origin) * 0.1, -(i + origin) * 0.2)
            for i in range(kwargs["steps"] + 1)
        ]
        if stop > 3 and len(calls) == stop - 2:
            result[-1] = FreeFallSample(0.01, float("nan"), 0)
        return result

    monkeypatch.setattr(determinism, "simulate_free_fall", simulate)
    monkeypatch.setattr(recording, "_device_details", lambda device: {"alias": device})
    output = tmp_path / "free"
    with pytest.raises(RuntimeError if stop <= 3 else ValueError):
        recording.record_determinism_probe(
            determinism.DeterminismProbeConfig(steps=4, snapshot_step=1), output
        )
    assert len(calls) == {4: 2, 5: 3}.get(stop, stop)
    progress = manifest(output)["progress"]
    assert progress["stage"] == stage and "checkpoint_step" not in progress
    if len(calls) == 3:
        assert progress["selected_step"] == 1
        assert calls[-1]["steps"] == 3
        assert (calls[-1]["initial_height_m"], calls[-1]["initial_velocity_z_m_s"]) == (
            0.9,
            -0.2,
        )
        assert progress["comparisons"] == ["replay"]
    else:
        assert "selected_step" not in progress and progress["comparisons"] == []


@pytest.mark.parametrize("failure", ["before", "after", "cached", "terminal", "zero"])
def test_prefix_contains_only_retained_assessments(
    seat: SafetyProbeConfig,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    failure: str,
) -> None:
    from dataclasses import asdict

    config = seat.scene
    if failure == "zero":
        config = safety.safety_reference(steps=0, device="cpu")
        seat = SafetyProbeConfig(config, 0)
    direct = safety.simulate_safety(config)
    cls = safety._SafetyScene
    advance = cls.advance
    role = "restored" if failure == "cached" else "reference"
    first, last = {
        "before": (0, 1),
        "after": (0, 2),
        "cached": (1, 1),
        "terminal": (0, 4),
        "zero": (0, 0),
    }[failure]

    def stop(*args: Any) -> None:
        raise RuntimeError("stop")

    def step(scene: Any, steps: int) -> None:
        if failure == "before" and scene.sample.step_index == 1:
            stop()
        advance(scene, steps)
        if failure in ("terminal", "after") and scene.sample.step_index == last:
            stop()

    restore = cls.restore_safety

    def accept(scene: Any, snapshot: Any) -> None:
        restore(scene, snapshot)
        scene.advance = stop

    monkeypatch.setattr(cls, "advance", step)
    monkeypatch.setattr(cls, "restore_safety", accept)
    if failure == "zero":
        monkeypatch.setattr(cls, "capture_safety", stop)
    output = tmp_path / failure
    with pytest.raises(RuntimeError, match="stop"):
        recording.record_safety_probe(seat, output)
    record = manifest(output)
    assert "assessment" not in record and "trajectories" not in record
    assert record["environment"]["device"] == {"alias": "cpu"}
    assert record["progress"]["observations"][role]["last_step"] == last
    assert list(record["partial_trajectories"]) == [role]
    pair = record["partial_trajectories"][role]
    for desc, key in ((pair, "path"), (pair["endpoint_csv"], "file")):
        assert desc["sample_count"] == last - first + 1
        assert (
            hashlib.sha256((output / desc[key]).read_bytes()).hexdigest()
            == desc["sha256"]
        )
    rows = [
        json.loads(line) for line in (output / pair["path"]).read_bytes().splitlines()
    ]
    assert rows == json.loads(json.dumps([asdict(x) for x in direct[first : last + 1]]))


@pytest.mark.parametrize("blocked", [False, True])
def test_primary_exception_survives_compounded_recovery_failures(
    seat: SafetyProbeConfig,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    blocked: bool,
) -> None:
    import traceback

    primary = ValueError("original")
    primary.add_note("existing")
    cause = RuntimeError("cause")
    context = KeyError("context")
    attempts = []

    def interrupt(*args: Any) -> None:
        try:
            raise context
        except KeyError:
            raise primary from cause

    def export(*args: Any) -> None:
        raise OSError("prefix unavailable")

    publish = Path.replace

    def replace(path: Path, target: Path) -> Path:
        status = json.loads(path.read_bytes())["status"]
        attempts.append(status)
        if status == "failed" and (blocked or len(attempts) == 2):
            raise OSError("no storage")
        return publish(path, target)

    monkeypatch.setattr(safety._SafetyScene, "capture_safety", interrupt)
    monkeypatch.setattr(recording, "_device_details", lambda _: {"alias": object()})
    monkeypatch.setattr(recording, "_write_safety_trajectory", export)
    monkeypatch.setattr(Path, "replace", replace)
    output = tmp_path / "failed"
    with pytest.raises(ValueError) as caught:
        recording.record_safety_probe(seat, output)
    assert (
        caught.value is primary
        and primary.__cause__ is cause
        and primary.__context__ is context
    )
    assert traceback.extract_tb(primary.__traceback__)[-1].name == "interrupt"
    assert attempts == ["running", "failed", "failed"]
    assert primary.__notes__[0] == "existing"
    assert "device" in primary.__notes__[1]
    assert "prefix unavailable" in primary.__notes__[2]
    assert "full failure" in primary.__notes__[3]
    if blocked:
        assert "reduced failure" in primary.__notes__[4]
        assert json.loads((output / "probe.json").read_bytes())["status"] == "running"
        record = json.loads((output / "probe.json.tmp").read_bytes())
    else:
        record = manifest(output)
    assert record["error"] == {"type": "ValueError", "message": "original"}
    assert record["progress"]["stage"] == "capture"
    assert "partial_trajectories" not in record


@pytest.mark.parametrize("reduced", [False, True])
def test_failed_publication_retains_all_hashed_files_without_results(
    seat: SafetyProbeConfig,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    reduced: bool,
) -> None:
    output = tmp_path / "result"
    publish = Path.replace
    attempts = []
    primary = OSError("manifest unavailable")

    def replace(path: Path, target: Path) -> Path:
        if target.name == "probe.json":
            data = json.loads(path.read_bytes())
            attempts.append(data)
            if data["status"] == "completed":
                raise primary
            if reduced and len(attempts) == 3:
                raise RuntimeError("first failure write")
        return publish(path, target)

    monkeypatch.setattr(Path, "replace", replace)
    with pytest.raises(OSError) as caught:
        recording.record_safety_probe(seat, output)
    assert caught.value is primary
    assert [r["status"] for r in attempts] == ["running", "completed", "failed"] + [
        "failed"
    ] * reduced
    assert attempts[1]["results"]["passed"]
    record = manifest(output)
    assert record["progress"]["stage"] == "write result"
    assert record["progress"]["report_returned"]
    assert record["trajectories"] == attempts[1]["trajectories"]
    for name, pair in record["trajectories"].items():
        for desc, key in ((pair, "path"), (pair["endpoint_csv"], "file")):
            assert desc["sample_count"] == (4 if name == "restored" else 5)
            assert (
                hashlib.sha256((output / desc[key]).read_bytes()).hexdigest()
                == desc["sha256"]
            )


@pytest.mark.parametrize("owner", ["device", "construction"])
@pytest.mark.parametrize("bad", [float("nan"), float("inf"), object()])
def test_invalid_metadata_cannot_poison_failed_probe(
    seat: SafetyProbeConfig,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    owner: str,
    bad: object,
) -> None:
    if owner == "device":
        monkeypatch.setattr(
            recording, "_device_details", lambda device: {"alias": device, "value": bad}
        )
    else:
        monkeypatch.setattr(
            safety._SafetyScene,
            "native_description",
            lambda _: {"solver_tolerance": bad},
        )
    output = tmp_path / owner
    with pytest.raises((ValueError, TypeError)):
        recording.record_safety_probe(seat, output)
    record = manifest(output)
    json.dumps(record, allow_nan=False)
    assert record["progress"]["stage"] == (
        "device details" if owner == "device" else "copy metadata"
    )
    assert record["progress"]["report_returned"]
    assert owner not in record["environment"] and owner not in record


def test_overflow_in_first_free_fall_interval_keeps_only_local_zero(
    simulation_device: str, tmp_path: Path
) -> None:
    from brics.determinism import DeterminismProbeConfig
    from brics.examples.free_fall import SimulationError

    # The initial height is finite but the first float32 update overflows.
    config = DeterminismProbeConfig(
        time_step_s=1e20, steps=2, snapshot_step=1, device=simulation_device
    )
    output = tmp_path / "overflow"
    with pytest.raises(SimulationError, match="Non-finite free-fall state"):
        recording.record_determinism_probe(config, output)
    record = manifest(output)
    assert record["progress"]["observations"] == {
        "reference": {"first_step": 0, "last_step": 0, "sample_count": 1}
    }
    assert "selected_step" not in record["progress"]
    assert "trajectories" not in record


@pytest.mark.parametrize("invalid", [False, True])
def test_only_evaluator_rejection_marks_a_measurement_failure(
    seat: SafetyProbeConfig,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    invalid: bool,
) -> None:
    from dataclasses import replace

    def reject(scene: Any, steps: int) -> None:
        if invalid:
            scene.safety_config = seat.scene
            scene.measurement_geometry = geometry()
            scene.contact_sample = replace(row(1), native_time_step_s=None)
            scene.previous_native_time = 0.002
            scene._assess(scene.safety_sample)
        raise ValueError("Missing or inconsistent native contact stage")

    monkeypatch.setattr(safety._SafetyScene, "advance", reject)
    output = tmp_path / "error"
    with pytest.raises(
        ValueError, match="Missing or inconsistent native contact stage"
    ):
        recording.record_safety_probe(seat, output)
    progress = manifest(output)["progress"]
    assert progress.get("invalid_measurement", False) is invalid
    assert progress["observations"]["reference"]["last_step"] == 0


@pytest.mark.parametrize("interruption", [KeyboardInterrupt, SystemExit])
def test_probe_interruption_and_next_call_have_no_inherited_state(
    seat: SafetyProbeConfig,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    interruption: type[BaseException],
) -> None:
    cls = safety._SafetyScene
    advance = cls.advance

    def stop(scene: Any, steps: int) -> None:
        if scene.sample.step_index == 1:
            raise interruption
        advance(scene, steps)

    output = tmp_path / "first"
    with monkeypatch.context() as patch, pytest.raises(interruption):
        patch.setattr(cls, "advance", stop)
        recording.record_safety_probe(seat, output)
    assert json.loads((output / "probe.json").read_bytes())["status"] == "running"

    def unavailable(*args: Any) -> None:
        raise RuntimeError("new failure")

    with (
        monkeypatch.context() as patch,
        pytest.raises(RuntimeError, match="new failure"),
    ):
        patch.setattr(cls, "__init__", unavailable)
        recording.record_safety_probe(seat, tmp_path / "second")
    record = manifest(tmp_path / "second")
    assert record["progress"]["observations"] == {}
    assert "checkpoint_step" not in record["progress"]
    assert "device" not in record["environment"]
    assert recording.record_safety_probe(seat, tmp_path / "third").passed


@pytest.mark.parametrize("side", ["replay", "restore", "both"])
def test_rejected_copies_never_become_exported_prefixes(
    seat: SafetyProbeConfig, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, side: str
) -> None:
    from dataclasses import replace

    from brics import safety_probe

    trajectories = safety_probe._probe_trajectories

    def edit(*args: Any) -> Any:
        reference, replay, restored, checkpoint, prior = trajectories(*args)
        if side == "both":
            reference[-1], replay[-1] = reference[-2], replay[-2]
        else:
            target = replay if side == "replay" else restored
            target[-1] = replace(target[-1], native_time_s=float("nan"))
        return reference, replay, restored, checkpoint, prior

    monkeypatch.setattr(safety_probe, "_probe_trajectories", edit)
    output = tmp_path / side
    with pytest.raises(ValueError, match="Invalid|Non-finite"):
        recording.record_safety_probe(seat, output)
    record = manifest(output)
    assert record["progress"]["stage"] == (
        "compare restore" if side == "restore" else "compare replay"
    )
    assert record["progress"]["comparisons"] == (
        ["replay"] if side == "restore" else []
    )
    assert "partial_trajectories" not in record and "trajectories" not in record
    assert list(output.iterdir()) == [output / "probe.json"]
