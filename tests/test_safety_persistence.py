"""Compare S0 files with independent, same-device, unrecorded histories."""

import csv
import hashlib
import json
from dataclasses import asdict, replace
from pathlib import Path
from typing import Any

import pytest

from brics import recording
from brics.examples import safety
from brics.safety import BoxGeometry, ExclusionZone


def _read_trajectory(
    directory: Path, descriptor: dict[str, Any], count: int
) -> list[dict[str, Any]]:
    endpoint = descriptor["endpoint_csv"]
    for entry, key in ((descriptor, "path"), (endpoint, "file")):
        assert entry["sample_count"] == count
        assert (
            entry["sha256"]
            == hashlib.sha256((directory / entry[key]).read_bytes()).hexdigest()
        )
    with (directory / endpoint["file"]).open(newline="") as stream:
        assert [int(row["step_index"]) for row in csv.DictReader(stream)] == list(
            range(count)
        )
    lines = (directory / descriptor["path"]).read_bytes().splitlines()
    assert len(lines) == count
    return [json.loads(line) for line in lines]


@pytest.mark.parametrize("stage", ["trajectory.csv", "run.json"])
@pytest.mark.parametrize(
    "reference,steps", [("seat", 2), ("seat", 0), ("zone", 5), ("overspeed", 210)]
)
def test_late_output_errors_preserve_every_assessed_boundary(
    simulation_device: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    stage: str,
    reference: safety.SafetyReference,
    steps: int,
) -> None:
    config = safety.safety_reference(reference, device=simulation_device, steps=steps)
    if reference == "zone":
        # Revision 2 face control: initially +2^-59 m, then inside under +0.2 N.
        zone = ExclusionZone(
            "near", BoxGeometry((0.06000000074505806, 0, -1), (0.01, 0.1, 0.1))
        )
        config = replace(config, zones=(zone,))
    direct = safety.simulate_safety(config)
    assert [s.contact.wind.actuation.time_s for s in direct] == [
        k * 0.002 for k in range(steps + 1)
    ]
    terminal = direct[-1]
    assert terminal.execution_status == "completed"
    assert terminal.contact.outcome == "unsuccessful"
    hazards = {a.hazard_id: a for a in terminal.assessments}
    if reference == "seat":
        assert len(hazards) == 7 and all(a.complete for a in hazards.values())
        assert sum(a.outcome == "no violation" for a in hazards.values()) == 5
        for name in ("landing-normal", "landing-tangent"):
            assert not hazards[name].applicable and hazards[name].outcome is None
        if not steps:
            assert terminal.contact.contacts is None
            assert all(
                a.exposure.observed_duration_s == a.exposure.sampled_s == 0
                for a in hazards.values()
                if a.exposure is not None
            )
    elif reference == "zone":
        near = hazards["zone:near"]
        assert near.violated and not near.complete and near.exposure is not None
        assert terminal.events[0].is_open
        assert near.exposure.sampled_s == 0.008
        assert near.exposure.continuous_lower_s == 0
        assert near.exposure.continuous_upper_s == 0.010
        assert near.exposure.unresolved_duration_s == 0.010
    else:
        # First loaded force stage at 0.416 s, reported one step later.
        assert terminal.landings[0].reporting_time_s == 0.418
        assert hazards["landing-normal"].outcome == "violation"
        assert hazards["landing-normal"].complete

    healthy = tmp_path / "healthy"
    recording.record_safety(config, healthy)
    control = json.loads((healthy / "run.json").read_bytes())
    assert control["status"] == "completed"
    expected = json.loads(json.dumps([asdict(s) for s in direct], allow_nan=False))
    assert _read_trajectory(healthy, control["trajectory"], steps + 1) == expected
    assert control["assessment"] == {
        "execution_status": "completed",
        "last_valid_step": steps,
        "last_valid_time_s": steps * 0.002,
        "task_outcome": "unsuccessful",
        "hazards": expected[-1]["assessments"],
        "events": expected[-1]["events"],
        "landings": expected[-1]["landings"],
        "unobserved_remainder": False,
    }

    # Interrupt replacement only after the temporary file has been written.
    original = Path.replace
    output = tmp_path / stage
    failure = OSError(f"cannot publish {stage}")
    attempts = []

    def fail_once(source: Path, target: Path) -> Path:
        if target == output / stage and (
            stage != "run.json"
            or json.loads(source.read_bytes())["status"] == "completed"
        ):
            attempts.append(target)
            if len(attempts) == 1:
                raise failure
        return original(source, target)

    with monkeypatch.context() as patch, pytest.raises(OSError) as caught:
        patch.setattr(Path, "replace", fail_once)
        recording.record_safety(config, output)
    assert caught.value is failure and attempts == [output / stage]
    record = json.loads((output / "run.json").read_bytes())
    assert record["status"] == "failed" and "trajectory" not in record
    assert record["error"] == {"type": "OSError", "message": str(failure)}
    assert record["parameters"]["contact"]["wind"]["actuation"]["steps"] == steps
    recovered = record["partial_trajectory"]
    assert _read_trajectory(output, recovered, steps + 1) == expected
    for name in (recovered["path"], recovered["endpoint_csv"]["file"]):
        assert (output / name).read_bytes() == (
            healthy / ("trajectory" + Path(name).suffix)
        ).read_bytes()
    assert record["assessment"] == control["assessment"]
    if stage == "run.json":
        assert recovered == control["trajectory"]
        assert {p.name for p in output.iterdir()} == {
            "trajectory.csv",
            "trajectory.jsonl",
            "run.json",
        }


@pytest.mark.parametrize("stage", ["measurement", "assessed"])
def test_final_interval_preserves_only_successfully_assessed_rows(
    simulation_device: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, stage: str
) -> None:
    config = safety.safety_reference(device=simulation_device, steps=2)
    direct = safety.simulate_safety(config)
    failure = RuntimeError("interrupted final interval")
    advance = safety._SafetyScene.advance
    evaluate = safety.evaluate_boundary
    observed = []

    def measure(*args: Any) -> safety.SafetySample:
        index = args[2].wind.actuation.step_index
        observed.append(index)
        if index == 2 and stage == "measurement":
            raise failure
        return evaluate(*args)

    def stop_after_assessment(scene: safety._SafetyScene, steps: int) -> Any:
        result = advance(scene, steps)
        if scene.sample.step_index == 2:
            raise failure
        return result

    monkeypatch.setattr(safety, "evaluate_boundary", measure)
    monkeypatch.setattr(safety._SafetyScene, "advance", stop_after_assessment)
    output = tmp_path / stage
    with pytest.raises(RuntimeError) as caught:
        recording.record_safety(config, output)
    assert caught.value is failure
    assert observed == [0, 1, 2]
    record = json.loads((output / "run.json").read_bytes())
    assert record["status"] == "failed"
    last = 2 if stage == "assessed" else 1
    rows = _read_trajectory(output, record["partial_trajectory"], last + 1)
    assert rows == json.loads(json.dumps([asdict(s) for s in direct[: last + 1]]))
    result = record["assessment"]
    assert result["last_valid_step"] == last
    assert result["last_valid_time_s"] == last * 0.002
    assert result["execution_status"] == ("completed" if last == 2 else "failed")
    assert result["unobserved_remainder"] is (last == 1)
    assert result["task_outcome"] == ("unsuccessful" if last == 2 else "pending")
    assert result["hazards"] == rows[-1]["assessments"]
