"""Check scene advice and recorder failures through the public CLI."""

import re
from pathlib import Path
from unittest.mock import Mock, PropertyMock

import pytest

from brics import cli
from brics.examples.safety import safety_reference
from brics.safety_probe import SafetyProbeConfig


def test_zone_advice_selects_only_safety(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    output = tmp_path / "zone"
    with pytest.raises(SystemExit) as caught:
        cli.main(["determinism", "--reference", "zone", "--output-dir", str(output)])
    assert caught.value.code == 2
    error = capsys.readouterr().err.splitlines()[-1]
    assert "--reference zone" in error and "--scene safety" in error
    assert "contact" not in error
    assert not output.exists()


def test_short_zone_probe_preserves_reference_and_capture(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    record = Mock()
    record.return_value.restoration_evidence = None
    monkeypatch.setattr(cli, "record_safety_probe", record)
    assert (
        cli.main(
            [
                "determinism",
                "--reference",
                "zone",
                "--scene",
                "safety",
                "--steps",
                "4",
                "--device",
                "cpu",
                "--output-dir",
                str(tmp_path),
            ]
        )
        == 0
    )
    scene = safety_reference("zone", steps=4, device="cpu")
    record.assert_called_once_with(SafetyProbeConfig(scene, 2), tmp_path)


_SCENES = ("free-fall", "pendulum", "actuation", "wind", "contact", "safety")


@pytest.mark.parametrize(
    ("option", "value", "eligible"),
    [
        ("--reference", "seat", ("contact", "safety")),
        ("--reference", "rim", ("contact", "safety")),
        ("--reference", "release", ("contact", "safety")),
        ("--reference", "zone", ("safety",)),
        ("--reference", "overspeed", ("safety",)),
        ("--reference", "hold", ("safety",)),
        ("--sequence", "hold", ("actuation", "wind")),
        ("--effort-limit-n", "22", ("actuation", "wind")),
        ("--force-x-world-n", "0", ("wind", "contact")),
        ("--gust-start-step", "0", ("wind", "contact")),
        ("--gust-duration-steps", "1", ("wind", "contact")),
        ("--gust-increment-x-world-n", "0", ("wind", "contact")),
        ("--initial-angle-rad", "0", ("pendulum", "actuation", "wind")),
        ("--mass-kg", "1", ("pendulum",)),
        ("--destination", "divergent", _SCENES[1:]),
    ],
)
def test_probe_advice_matches_scenes_that_accept_the_option(
    option: str,
    value: str,
    eligible: tuple[str, ...],
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    output = tmp_path / "probe"
    gust = {
        "--gust-start-step": "0",
        "--gust-duration-steps": "1",
        "--gust-increment-x-world-n": "0",
    }
    for scene in _SCENES:
        name = "determinism" if scene == "free-fall" else scene
        recorder = Mock()
        recorder.return_value.restoration_evidence = None
        monkeypatch.setattr(cli, f"record_{name}_probe", recorder)
        args = [
            "determinism",
            f"{option}={value}",
            "--scene",
            scene,
            "--output-dir",
            str(output),
        ]
        if scene in eligible:
            if option in gust:
                args.extend(f"{key}={v}" for key, v in gust.items() if key != option)
            assert cli.main(args) == 0
            recorder.assert_called_once()
            assert not capsys.readouterr().err
        else:
            with pytest.raises(SystemExit) as caught:
                cli.main(args)
            assert caught.value.code == 2
            recorder.assert_not_called()
            error = capsys.readouterr().err.splitlines()[-1]
            assert option in error
            if option == "--reference":
                assert value in error
            assert set(re.findall(r"--scene ([a-z-]+)", error)) == set(eligible)
        assert not output.exists()


@pytest.mark.parametrize("columns", [54, 110])
def test_probe_help_scopes_each_shared_option(
    columns: int, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("COLUMNS", str(columns))
    with pytest.raises(SystemExit) as caught:
        cli.main(["determinism", "--help"])
    assert caught.value.code == 0
    help_text = capsys.readouterr().out

    def description(option: str) -> str:
        block = help_text.split(f"\n  --{option} ", 1)[1].split("\n  --", 1)[0]
        return " ".join(block.lower().split())

    assert "default" in description("scene") and "free-fall" in description("scene")
    for option, scenes in [
        ("initial-angle-rad", ("pendulum", "actuation", "wind")),
        ("sequence", ("actuation", "wind")),
        ("effort-limit-n", ("actuation", "wind")),
        ("force-x-world-n", ("wind", "contact")),
        ("gust-start-step", ("wind", "contact")),
        ("gust-duration-steps", ("wind", "contact")),
        ("gust-increment-x-world-n", ("wind", "contact")),
    ]:
        assert all(scene in description(option) for scene in scenes)
    assert "safety only" in description("reference")
    assert "reference" in description("steps") and "5 s" in description("steps")
    assert "20" in description("snapshot-step") and "final" in description(
        "snapshot-step"
    )
    assert "free-fall" in description("destination")


def test_conflict_can_be_fixed_by_removing_only_the_force(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    recorder = Mock()
    recorder.return_value.restoration_evidence = None
    monkeypatch.setattr(cli, "record_safety_probe", recorder)
    args = [
        "determinism",
        "--scene",
        "safety",
        "--reference",
        "zone",
        "--output-dir",
        str(tmp_path),
    ]
    with pytest.raises(SystemExit) as caught:
        cli.main([*args, "--force-x-world-n", "0"])
    assert caught.value.code == 2
    recorder.assert_not_called()
    error = capsys.readouterr().err.splitlines()[-1]
    assert "--force-x-world-n" in error and "remove" in error.lower()
    assert cli.main(args) == 0
    recorder.assert_called_once_with(
        SafetyProbeConfig(safety_reference("zone"), 500), tmp_path
    )


@pytest.mark.parametrize("scene", ["wind", "contact"])
def test_incomplete_gust_names_all_required_flags(
    scene: str, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    output = tmp_path / "partial"
    with pytest.raises(SystemExit) as caught:
        cli.main([scene, "--gust-start-step", "0", "--output-dir", str(output)])
    assert caught.value.code == 2
    error = capsys.readouterr().err.splitlines()[-1]
    for flag in (
        "--gust-start-step",
        "--gust-duration-steps",
        "--gust-increment-x-world-n",
    ):
        assert flag in error
    assert not output.exists()


@pytest.mark.parametrize("scene", _SCENES)
@pytest.mark.parametrize("probe", [False, True], ids=["run", "probe"])
@pytest.mark.parametrize(
    "kind", [ValueError, TypeError, KeyError, cli.SimulationError, OSError]
)
def test_recorder_failure_preserves_unexpected_errors_and_reports_expected_ones(
    scene: str,
    probe: bool,
    kind: type[Exception],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    name = "determinism" if probe and scene == "free-fall" else scene.replace("-", "_")
    command = ["determinism", "--scene", scene] if probe else [scene]
    args = [*command, "--output-dir", str(tmp_path)]
    cause = RuntimeError("original cause")
    error = kind("failure during execution")
    error.add_note("failure record unavailable")

    def fail(config: object, output: Path) -> None:
        try:
            raise cause
        except RuntimeError:
            raise error from cause

    record = Mock(side_effect=fail)
    monkeypatch.setattr(cli, f"record_{name}{'_probe' if probe else ''}", record)
    if isinstance(error, (cli.SimulationError, OSError)):
        assert cli.main(args) == 1
        captured = capsys.readouterr()
        assert "failure during execution" in captured.err
        assert "failure record unavailable" in captured.err
    else:
        with pytest.raises(kind) as caught:
            cli.main(args)
        assert caught.value is error
        assert caught.traceback[-1].name == "fail"
        assert error.__cause__ is error.__context__ is cause
        assert error.__notes__ == ["failure record unavailable"]
        captured = capsys.readouterr()
        assert not captured.err
    assert not captured.out
    record.assert_called_once()


@pytest.mark.parametrize("scene", ["actuation", "wind", "contact", "safety"])
def test_error_reading_a_completed_report_is_not_a_recording_failure(
    scene: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    error = OSError("unexpected report access")
    report = Mock()
    report.restoration_evidence = None
    type(report).passed = PropertyMock(side_effect=error)
    monkeypatch.setattr(cli, f"record_{scene}_probe", Mock(return_value=report))
    with pytest.raises(OSError) as caught:
        cli.main(["determinism", "--scene", scene, "--output-dir", str(tmp_path)])
    assert caught.value is error
    captured = capsys.readouterr()
    assert not captured.err and "Saved" not in captured.out
