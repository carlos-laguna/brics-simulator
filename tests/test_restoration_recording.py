"""Placement probes retain comparison, coverage and recording outcomes separately."""

import hashlib
import json
from pathlib import Path

import pytest

from brics import cli, recording
from brics.contact_probe import ContactProbeConfig
from brics.examples import contact, safety
from brics.safety_probe import SafetyProbeConfig


@pytest.mark.parametrize("scene", ["contact", "safety"])
@pytest.mark.parametrize("drive", ["fresh", "observed", "unexercised"])
def test_exact_cli_probe_identifies_coverage_and_preserves_three_trajectories(
    scene: str,
    drive: str,
    simulation_device: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output = tmp_path / "probe"
    destination = "fresh" if drive == "fresh" else "divergent"
    if drive == "unexercised":
        # Controlled selection, retaining the ordinary engine, restore and writer.
        monkeypatch.setattr(contact, "_diagnostic_force", lambda rows, magnitude_n: 0.0)
    k = 2 if scene == "safety" else 1
    code = cli.main(
        [
            "determinism",
            "--scene",
            scene,
            "--device",
            simulation_device,
            "--steps",
            "2",
            "--destination",
            destination,
            "--snapshot-step",
            str(k),
            "--output-dir",
            str(output),
        ]
    )
    assert code == 0
    message = capsys.readouterr().out
    record = json.loads((output / "probe.json").read_bytes())
    assert record["schema_version"] == 1 and record["status"] == "completed"
    assert (
        record["results"]["passed"]
        and record["checkpoint"]["destination"] == destination
    )
    evidence = record["restoration_evidence"]
    status = "not-requested" if drive == "fresh" else drive
    assert evidence["version"] == 1 and evidence["physical_divergence"] == status
    assert status.replace("-", " ") in message
    if scene == "safety":
        assert "cached boundary only" in message
    if destination == "fresh":
        assert evidence["matched"] is record["checkpoint"]["divergent_history"] is None
    else:
        q = evidence["matched"]["quantities"]
        witness = q["native_wind_force_world_n"]["first_difference"]
        if drive == "observed":
            assert witness["destination_step"] == witness["reference_step"] == 1
            assert witness["reference"] == [0, 0, 0] and witness["destination"][0] > 0
        else:
            assert witness is None and evidence["matched"]["identical_rows"] == 3
    assert set(record["trajectories"]) == {"reference", "replay", "restored"}
    for name, descriptor in record["trajectories"].items():
        for entry, key in ((descriptor, "path"), (descriptor["endpoint_csv"], "file")):
            assert entry["sample_count"] == (3 - k if name == "restored" else 3)
            assert (
                hashlib.sha256((output / entry[key]).read_bytes()).hexdigest()
                == entry["sha256"]
            )
    with pytest.raises(FileExistsError):
        recording.record_contact_probe(ContactProbeConfig(), output)


@pytest.mark.parametrize("scene", ["contact", "safety"])
def test_failed_diagnostic_is_not_a_completed_unexercised_probe(
    scene: str,
    simulation_device: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    primary = RuntimeError("injected failure during private drive")
    select = contact._ContactScene._select_command
    targets = []

    def interrupt(target: contact._ContactScene, index: int) -> None:
        if target.wind_config != target.contact_config.wind and index == 1:
            targets.append(target)
            raise primary
        select(target, index)

    monkeypatch.setattr(contact._ContactScene, "_select_command", interrupt)
    output = tmp_path / "failed"
    with pytest.raises(RuntimeError) as caught:
        if scene == "contact":
            recording.record_contact_probe(
                ContactProbeConfig(
                    contact.contact_reference(device=simulation_device, steps=2),
                    1,
                    "divergent",
                ),
                output,
            )
        else:
            recording.record_safety_probe(
                SafetyProbeConfig(
                    safety.safety_reference(device=simulation_device, steps=2),
                    1,
                    "divergent",
                ),
                output,
            )
    assert caught.value is primary
    (target,) = targets
    assert target.wind_config == target.contact_config.wind
    assert target.config == target.wind_config.actuation
    record = json.loads((output / "probe.json").read_bytes())
    assert record["status"] == "failed" and record["error"]["message"] == str(primary)
    assert "results" not in record and "restoration_evidence" not in record
    progress = record["progress"]
    assert progress["stage"] == "destination drive"
    assert progress["checkpoint_step"] == 1
    assert {
        role: rows["last_step"] for role, rows in progress["observations"].items()
    } == {"reference": 2, "replay": 2, "destination": 1}
    if scene == "safety":
        assert record["partial_trajectories"]["destination"]["sample_count"] == 2


@pytest.mark.parametrize("scene", ["contact", "safety"])
def test_completed_mismatch_keeps_measured_divergence_and_first_bad_row(
    scene: str,
    simulation_device: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from dataclasses import replace

    if scene == "contact":
        simulate = contact.simulate_contact

        def altered_replay(
            config: contact.ContactConfig,
        ) -> list[contact.ContactSample]:
            rows = simulate(config)
            rows[-1] = replace(rows[-1], wind=replace(rows[-1].wind, wind_phase="gust"))
            return rows

        monkeypatch.setattr(contact, "simulate_contact", altered_replay)
    else:
        restore = safety._SafetyScene.restore_safety

        def omit_exposure(
            target: safety._SafetyScene, snapshot: safety.SafetyCheckpoint
        ) -> None:
            restore(target, snapshot)
            row = target.safety_sample
            assessments = tuple(
                replace(a, exposure=replace(a.exposure, observed_duration_s=0.0))
                if a.hazard_id == "zone:side" and a.exposure
                else a
                for a in row.assessments
            )
            target.safety_sample = replace(row, assessments=assessments)

        monkeypatch.setattr(safety._SafetyScene, "restore_safety", omit_exposure)

    output = tmp_path / "mismatch"
    assert (
        cli.main(
            [
                "determinism",
                "--scene",
                scene,
                "--device",
                simulation_device,
                "--destination",
                "divergent",
                "--steps",
                "3",
                "--snapshot-step",
                "2",
                "--output-dir",
                str(output),
            ]
        )
        == 1
    )
    record = json.loads((output / "probe.json").read_bytes())
    assert record["status"] == "completed"
    assert record["restoration_evidence"]["physical_divergence"] == "observed"
    result = record["results"]
    assert not result["passed"]
    assert result["restore"]["identical"] == (scene == "contact")
    assert result["replay"]["identical"] == (scene == "safety")
    if scene == "contact":
        divergence = result["replay"]["first_divergence"]
        assert divergence["field"] == "wind.wind_phase"
        assert divergence["candidate_sample"]["wind"]["actuation"]["step_index"] == 3
    else:
        divergence = result["restore"]["first_divergence"]
        assert divergence["field"].endswith(".exposure.observed_duration_s")
        assert (
            divergence["candidate_sample"]["contact"]
            == divergence["reference_sample"]["contact"]
        )
        assert (
            divergence["candidate_sample"]["contact"]["wind"]["actuation"]["step_index"]
            == 2
        )
