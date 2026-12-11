"""Installed contact commands and complete raw records, including failure semantics."""

import builtins
import json
import os
import subprocess
import sys
import sysconfig
from pathlib import Path
from typing import Any

import pytest

from brics import cli, recording
from brics.contact_probe import ContactProbeConfig
from brics.examples.contact import contact_reference, simulate_contact
from brics.examples.free_fall import SimulationError


@pytest.mark.parametrize("probe", [False, True])
def test_contact_recording_validates_before_output(tmp_path: Path, probe: bool) -> None:
    function = recording.record_contact_probe if probe else recording.record_contact
    with pytest.raises(TypeError):
        function(None, tmp_path / "invalid")
    assert not (tmp_path / "invalid").exists()
    with pytest.raises(FileExistsError):
        function(ContactProbeConfig() if probe else contact_reference(), tmp_path)


@pytest.mark.parametrize("missing", ["newton", "warp", "mujoco", "mujoco_warp"])
def test_contact_help_and_validation_need_no_engine(
    monkeypatch: pytest.MonkeyPatch, missing: str
) -> None:
    original = builtins.__import__

    def load(name: str, *args: Any, **kwargs: Any) -> Any:
        if name == missing:
            raise ModuleNotFoundError(name, name=name)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", load)
    with pytest.raises(SystemExit) as caught:
        cli.main(["contact", "--help"])
    assert caught.value.code == 0
    with pytest.raises(SimulationError, match=r"brics\[newton\]"):
        simulate_contact(contact_reference(steps=0))


@pytest.mark.parametrize(
    "args",
    [
        ["contact", "--reference", "socket"],
        ["contact", "--steps", "-1"],
        ["contact", "--time-step-s", ".004"],
        ["contact", "--force-x-world-n", "nan"],
        ["contact", "--gust-start-step", "2"],
        ["determinism", "--scene", "contact", "--tolerance", ".01"],
        ["determinism", "--scene", "contact", "--sequence", "hold"],
        ["determinism", "--scene", "contact", "--mass-kg", "2"],
        ["determinism", "--scene", "wind", "--reference", "seat"],
    ],
)
def test_invalid_contact_cli_has_no_side_effects(
    tmp_path: Path, args: list[str]
) -> None:
    with pytest.raises(SystemExit) as caught:
        cli.main([*args, "--output-dir", str(tmp_path / "invalid")])
    assert caught.value.code == 2 and not (tmp_path / "invalid").exists()


@pytest.mark.parametrize("probe", [False, True])
def test_contact_recording_preserves_original_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, probe: bool
) -> None:
    error = RuntimeError("native contact failure")

    def fail(*args: Any, **kwargs: Any) -> Any:
        raise error

    monkeypatch.setattr(
        recording, "run_contact_probe" if probe else "_recorded_contact", fail
    )
    function = recording.record_contact_probe if probe else recording.record_contact
    with pytest.raises(RuntimeError) as caught:
        function(
            ContactProbeConfig() if probe else contact_reference(), tmp_path / "failed"
        )
    assert caught.value is error
    record = json.loads(
        (tmp_path / "failed" / ("probe.json" if probe else "run.json")).read_text()
    )
    assert record["status"] == "failed" and record["error"]["message"] == str(error)


@pytest.mark.parametrize("reference,probe", [("seat", True), ("rim", False)])
def test_installed_contact_records_every_interval_and_full_restored_future(
    simulation_device: str, tmp_path: Path, reference: str, probe: bool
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
            "contact",
            "--snapshot-step",
            "550",
            "--destination",
            "divergent",
        ]
        if probe
        else ["contact"]
    )
    output = tmp_path / "actual"
    result = subprocess.run(
        [
            *command,
            *args,
            "--reference",
            reference,
            "--device",
            simulation_device,
            "--output-dir",
            str(output),
        ],
        capture_output=True,
        text=True,
        timeout=180,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    record = json.loads((output / ("probe.json" if probe else "run.json")).read_text())
    assert record["status"] == "completed" and record["backend"]["fixture_contact"]
    prefix = "reference" if probe else "trajectory"
    rows = [
        json.loads(line)
        for line in (output / f"{prefix}.jsonl").read_text().splitlines()
    ]
    assert len(rows) == (1501 if reference == "seat" else 501)
    assert rows[0]["contacts"] is None and rows[1]["contacts"] == []
    assert any(row["contacts"] for row in rows)
    assert rows[-1]["outcome"] == ("seated" if reference == "seat" else "rim-strike")
    assert record["construction"]["native_collision"]
    for k, row in enumerate(rows[1:]):
        assert row["contact_time_s"] == k * 0.002
        assert row["wind"]["actuation"]["time_s"] == (k + 1) * 0.002
    if probe:
        restored = [
            json.loads(line)
            for line in (output / "restored.jsonl").read_text().splitlines()
        ]
        assert restored == rows[550:]
        assert (
            record["results"]["replay"]["identical"]
            and record["results"]["restore"]["identical"]
        )
        assert record["checkpoint"]["divergent_history"]["ever_loaded"] is False


@pytest.mark.parametrize("fault", ["event", "nonfinite", "output"])
def test_contact_mismatch_failure_and_output_error_are_distinct(
    simulation_device: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    from dataclasses import replace

    from brics.examples.contact import _ContactScene

    config = ContactProbeConfig(
        contact_reference(device=simulation_device, steps=560), 550
    )
    if fault == "output":
        original_write = recording._write_record

        def fail_output(path: Path, record: dict[str, Any]) -> None:
            if record["status"] == "completed":
                raise OSError("contact output failed")
            original_write(path, record)

        monkeypatch.setattr(recording, "_write_record", fail_output)
    else:
        original_restore = _ContactScene.restore_contact

        def corrupt(self: _ContactScene, snapshot: Any) -> None:
            original_restore(self, snapshot)
            self.contact_sample = replace(
                self.contact_sample,
                **(
                    {"events": ()}
                    if fault == "event"
                    else {"seating_dwell_s": float("nan")}
                ),
            )

        monkeypatch.setattr(_ContactScene, "restore_contact", corrupt)
    output = tmp_path / fault
    if fault == "event":
        report = recording.record_contact_probe(config, output)
        assert (
            report.replay.identical
            and not report.restore.identical
            and not report.passed
        )
    else:
        with pytest.raises(
            OSError if fault == "output" else ValueError,
            match="output failed|Non-finite",
        ):
            recording.record_contact_probe(config, output)
    record = json.loads((output / "probe.json").read_text())
    assert record["status"] == ("completed" if fault == "event" else "failed")


def test_contact_unavailable_device_has_no_fallback(simulation_device: str) -> None:
    with pytest.raises(SimulationError, match="unavailable"):
        simulate_contact(contact_reference(device="cuda:999999", steps=0))
