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
