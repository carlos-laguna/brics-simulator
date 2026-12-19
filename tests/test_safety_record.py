"""Inspect writer output with controlled observations and no native dependencies."""

import hashlib
import json
from dataclasses import asdict, replace
from pathlib import Path
from typing import Any

import pytest

from brics import recording
from brics._placement_safety import evaluate_boundary
from brics.examples.contact import ContactSample
from brics.safety import BoxGeometry, ExclusionZone, SafetyConfig, SafetySample
from brics.safety_record import inspect_safety_record
from tests.test_contact_probe import samples as contact_samples
from tests.test_safety_evaluator import config, geometry, row


def _record(
    path: Path,
    monkeypatch: pytest.MonkeyPatch,
    observations: list[ContactSample],
    zones: tuple[ExclusionZone, ...] = (),
) -> Path:
    """Use the actual evaluator and exporter around a synthetic contact history."""
    scene_config = config(steps=len(observations) - 1, zones=zones)

    class Scene:
        def __init__(self, scene: SafetyConfig) -> None:
            self.history: list[SafetySample] = []
            for i, contact in enumerate(observations):
                sample = evaluate_boundary(
                    scene,
                    geometry(),
                    replace(contact, outcome="unsuccessful")
                    if i == len(observations) - 1
                    else contact,
                    i * 0.002,
                    self.history[-1] if i else None,
                )
                self.history.append(sample)

        def native_description(self) -> dict[str, Any]:
            return {}

        def advance_safety(self, steps: int) -> list[SafetySample]:
            return self.history

    monkeypatch.setattr(recording, "_SafetyScene", Scene)
    monkeypatch.setattr(recording, "_device_details", lambda _: {})
    recording.record_safety(scene_config, path)
    return path


@pytest.fixture
def run(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    return _record(tmp_path / "run", monkeypatch, [row(i) for i in range(3)])


def _manifest(run: Path) -> dict[str, Any]:
    return json.loads((run / "run.json").read_bytes())


def _save(run: Path, manifest: dict[str, Any]) -> None:
    (run / "run.json").write_text(json.dumps(manifest), encoding="utf-8")


def _snapshot(run: Path) -> dict[Path, bytes]:
    return {p: p.read_bytes() for p in run.iterdir()}


def test_completed_record_keeps_producer_and_task_without_writing(run: Path) -> None:
    manifest = _manifest(run)
    manifest["code_sha256"] = "a" * 64
    _save(run, manifest)
    before = _snapshot(run)
    result = inspect_safety_record(run)
    assert result.status == result.execution_status == "completed"
    assert result.code_sha256 == "a" * 64
    assert (result.last_valid_step, result.last_valid_time_s, result.time_step_s) == (
        2,
        0.004,
        0.002,
    )
    assert result.task_outcome == "unsuccessful"
    assert not result.unobserved_remainder
    assert _snapshot(run) == before


def test_fresh_zero_budget_still_has_an_endpoint(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    result = inspect_safety_record(_record(tmp_path / "zero", monkeypatch, [row(0)]))
    assert result.last_valid_step == result.last_valid_time_s == 0


@pytest.mark.parametrize(
    "key,value",
    [
        ("schema_version", True),
        ("schema_version", 2),
        ("scenario", "contact"),
        ("status", "running"),
        ("status", "failed"),
        ("status", "partial"),
        ("version", "unknown"),
        ("geometry_revision", 1),
        ("exposure", "other"),
        ("execution_status", "failed"),
        ("unobserved_remainder", 0),
        ("last_valid_step", True),
        ("last_valid_time_s", 0.002),
        ("task_outcome", "seated"),
        ("steps", True),
        ("time_step_s", False),
        ("code_sha256", "abc"),
    ],
)
def test_rejects_unsupported_or_contradictory_run(
    run: Path, key: str, value: object
) -> None:
    manifest = _manifest(run)
    for group in (
        manifest,
        manifest["assessment"],
        manifest["backend"]["safety"],
        manifest["parameters"]["contact"]["wind"]["actuation"],
    ):
        if key in group:
            group[key] = value
            break
    _save(run, manifest)
    with pytest.raises(ValueError, match=key):
        inspect_safety_record(run)


def test_recovered_full_pair_does_not_override_export_failure(run: Path) -> None:
    manifest = _manifest(run)
    manifest["status"] = "failed"
    manifest["partial_trajectory"] = manifest.pop("trajectory")
    _save(run, manifest)
    with pytest.raises(ValueError, match="status.*failed.*execution.*completed"):
        inspect_safety_record(run)


def test_probe_only_directory_has_no_run_manifest(tmp_path: Path) -> None:
    (tmp_path / "probe.json").write_text("{}")
    with pytest.raises(FileNotFoundError, match="run.json.*probe"):
        inspect_safety_record(tmp_path)


@pytest.mark.parametrize("name", ["run.json", "trajectory.csv", "trajectory.jsonl"])
@pytest.mark.parametrize("link", ["symbolic", "hard", "directory"])
def test_rejects_links_and_non_regular_files(run: Path, name: str, link: str) -> None:
    path = run / name
    target = path.rename(run.parent / name)
    if link == "symbolic":
        path.symlink_to(target)
    elif link == "hard":
        path.hardlink_to(target)
    else:
        path.mkdir()
    with pytest.raises(ValueError, match=name):
        inspect_safety_record(run)


@pytest.mark.parametrize("csv", [False, True])
@pytest.mark.parametrize(
    "fault", ["../outside", "/absolute", "./alias", "sample_count", "sha256"]
)
def test_checks_both_descriptors_and_preserves_bad_inputs(
    run: Path, csv: bool, fault: str
) -> None:
    manifest = _manifest(run)
    spec = manifest["trajectory"]
    if csv:
        spec = spec["endpoint_csv"]
    key = "file" if csv else "path"
    path = run / spec[key]
    if fault == "sha256":
        with path.open("ab") as stream:
            stream.write(b" ")
    elif fault == "sample_count":
        spec[fault] -= 1
    else:
        spec[key] = "./" + path.name if fault == "./alias" else fault
    _save(run, manifest)
    before = _snapshot(run)
    with pytest.raises(
        ValueError, match=fault if fault in {"sample_count", "sha256"} else key
    ):
        inspect_safety_record(run)
    assert _snapshot(run) == before


def _rewrite(run: Path, lines: list[str], *, csv: bool = False) -> None:
    manifest = _manifest(run)
    spec = manifest["trajectory"]
    if csv:
        spec = spec["endpoint_csv"]
    path = run / spec["file" if csv else "path"]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    spec["sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    _save(run, manifest)


@pytest.mark.parametrize("csv", [False, True])
@pytest.mark.parametrize("extra", [False, True])
def test_counts_actual_data_rows_after_rehash(
    run: Path, csv: bool, extra: bool
) -> None:
    lines = (
        (run / ("trajectory.csv" if csv else "trajectory.jsonl"))
        .read_text()
        .splitlines()
    )
    _rewrite(run, [*lines, lines[-1]] if extra else lines[:-1], csv=csv)
    with pytest.raises(ValueError, match="row count"):
        inspect_safety_record(run)


@pytest.mark.parametrize(
    "old,new",
    [("step_index", "time_s"), ("1,0.002", "0,0.002"), ("2,0.004", "2,0.002")],
)
def test_endpoint_csv_matches_grid(run: Path, old: str, new: str) -> None:
    lines = (run / "trajectory.csv").read_text().replace(old, new, 1).splitlines()
    _rewrite(run, lines, csv=True)
    with pytest.raises(ValueError, match="trajectory.csv.*(step_index|time_s)"):
        inspect_safety_record(run)


def _history(run: Path) -> list[dict[str, Any]]:
    return [
        json.loads(line)
        for line in (run / "trajectory.jsonl").read_bytes().splitlines()
    ]


def _rehash(run: Path, rows: list[dict[str, Any]]) -> None:
    _rewrite(run, [json.dumps(sample) for sample in rows])


@pytest.mark.parametrize(
    "step,key,value",
    [
        (0, "contacts", []),
        (0, "native_contact_time_s", 0.0),
        (0, "native_time_step_s", 0.002),
        (0, "native_time_s", False),
        (1, "contacts", None),
        (1, "contact_time_s", 0.002),
        (1, "step_index", True),
        (1, "step_index", 0),
        (1, "step_index", 2),
        (2, "time_s", 0.002),
        (2, "native_time_step_s", 0),
        (2, "native_contact_time_s", 0.001),
        (2, "native_time_s", 0.006),
        (2, "version", "other"),
        (2, "execution_status", "running"),
    ],
)
def test_consecutive_endpoints_and_preceding_force_stages(
    run: Path, step: int, key: str, value: object
) -> None:
    rows = _history(run)
    sample = rows[step]
    contact = sample["contact"]
    for obj in (sample, contact, contact["wind"]["actuation"]):
        if key in obj:
            obj[key] = value
            break
    _rehash(run, rows)
    with pytest.raises(ValueError, match=rf"trajectory.jsonl row {step + 1}.*{key}"):
        inspect_safety_record(run)


def test_native_clock_can_accumulate_differently(run: Path) -> None:
    rows = _history(run)
    native_dt = 0.0020000000949949026
    for i in (1, 2):
        rows[i]["native_time_s"] = i * native_dt
        rows[i]["contact"].update(
            native_contact_time_s=(i - 1) * native_dt, native_time_step_s=native_dt
        )
        for margin in rows[i]["margins"]:
            margin["native_time_s"] = (
                i - int(margin["stage"] == "native-force")
            ) * native_dt
    _rehash(run, rows)
    assert inspect_safety_record(run).last_valid_time_s == 0.004


@pytest.mark.parametrize(
    "bad", ['"extra": NaN', '"extra": 1e400', '"phase": "landing"', '"broken":']
)
def test_even_the_last_json_object_must_be_unambiguous(run: Path, bad: str) -> None:
    lines = (run / "trajectory.jsonl").read_text().splitlines()
    lines[-1] = lines[-1][:-1] + ", " + bad + "}"
    _rewrite(run, lines)
    with pytest.raises(
        ValueError, match="trajectory.jsonl row 3.*(non-finite|duplicate|Expecting)"
    ):
        inspect_safety_record(run)


@pytest.fixture
def reloaded(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    # A rising start disarms the seat. Step one arms it only for the next interval.
    contacts = contact_samples()[1].contacts
    assert contacts
    normal = replace(
        contacts[0],
        point_world_m=(0, 0, -1.0704),
        relative_normal_velocity_m_s=-0.04,
        payload_point_velocity_world_m_s=(0, 0, -0.04),
        relative_velocity_world_m_s=(0, 0, -0.04),
    )
    tangent = replace(
        normal,
        native_index=2,
        relative_normal_velocity_m_s=0,
        payload_point_velocity_world_m_s=(0.01, 0, 0),
        relative_velocity_world_m_s=(0.01, 0, 0),
        tangential_speed_m_s=0.01,
    )
    return _record(
        tmp_path / "reload",
        monkeypatch,
        [
            row(0, vz=0.001),
            replace(row(1), contacts=(tangent, normal)),
            replace(row(2), contacts=(normal,)),
            row(3),
            replace(row(4), contacts=(normal,)),
        ],
    )


def test_landing_uses_prior_permission_and_distinct_speed_witnesses(
    reloaded: Path,
) -> None:
    first, second = inspect_safety_record(reloaded).landings
    assert (first.index, first.surface, first.phase, first.permitted) == (
        0,
        "seat",
        "approach",
        False,
    )
    assert first.onset_bracket_s == (None, 0.0)
    assert first.reporting_time_s == 0.002
    assert first.loaded_native_indices == (0, 2)
    assert (first.maximum_approaching_speed_m_s, first.normal_witness_native_index) == (
        0.04,
        0,
    )
    assert (
        first.maximum_tangential_speed_m_s,
        first.tangential_witness_native_index,
    ) == (0.01, 2)
    assert (second.index, second.phase, second.permitted) == (1, "landing", True)
    assert second.onset_bracket_s == (0.004, 0.006)
    assert second.reporting_time_s == 0.008


@pytest.mark.parametrize(
    "key,value",
    [
        ("reporting_time_s", 0.004),
        ("onset_bracket_s", [0, 0]),
        ("index", False),
        ("phase", "dwell"),
        ("permitted", True),
        ("surface", "rim_x_neg"),
        ("normal_witness_native_index", 2),
        ("maximum_tangential_speed_m_s", False),
        ("points", []),
    ],
)
def test_inconsistent_first_landing_even_with_intact_final_record(
    reloaded: Path, key: str, value: object
) -> None:
    rows = _history(reloaded)
    rows[1]["landings"][0][key] = value
    _rehash(reloaded, rows)
    with pytest.raises(ValueError, match=rf"row 2.*{key}"):
        inspect_safety_record(reloaded)


def test_landing_cannot_disappear_during_loading(reloaded: Path) -> None:
    rows = _history(reloaded)
    rows[2]["landings"] = []
    _rehash(reloaded, rows)
    with pytest.raises(ValueError, match="row 3.*landings"):
        inspect_safety_record(reloaded)


def test_first_reports_keep_channels_and_evaluating_phase(reloaded: Path) -> None:
    forbidden, first, second = inspect_safety_record(reloaded).events
    assert (forbidden.event_index, forbidden.hazard_id, forbidden.channel_id) == (
        0,
        "forbidden-contact",
        "native:seat",
    )
    assert forbidden.phase == "approach"
    assert forbidden.policy_id == "forbidden-native-v1"
    assert forbidden.stage == "native-force"
    assert forbidden.onset_bracket_s == (None, 0.0)
    assert forbidden.time_s == 0.0 and forbidden.reporting_time_s == 0.002
    assert forbidden.landing_index is None and not forbidden.is_open
    assert first.event_type == second.event_type == "landing"
    assert first.hazard_id == second.hazard_id == "landing-normal"
    assert (first.landing_index, second.landing_index) == (0, 1)
    assert second.onset_bracket_s == (0.004, 0.006)
    assert not second.is_open


def test_final_geometry_does_not_require_a_future_native_observation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    run = _record(
        tmp_path / "geometry", monkeypatch, [row(0, x=0.08), row(1, z=-1.0205)]
    )
    result = inspect_safety_record(run)
    assert not result.landings
    event = next(e for e in result.events if e.channel_id == "geometry:seat")
    assert event.stage == "endpoint" and event.phase == "approach" and event.is_open
    assert event.onset_bracket_s == (0.0, 0.002)
    assert event.time_s == event.reporting_time_s == 0.002


@pytest.mark.parametrize(
    "field,value",
    [
        ("reporting_time_s", -0.002),
        ("reporting_time_s", 0.004),
        ("time_s", 0.002),
        ("phase", "dwell"),
        ("policy_id", "seat-top-v1"),
        ("available", 1),
        ("stage", "endpoint"),
    ],
)
def test_first_event_must_match_its_evaluating_margin(
    reloaded: Path, field: str, value: object
) -> None:
    rows = _history(reloaded)
    rows[1]["events"][0]["first"][field] = value
    _rehash(reloaded, rows)
    with pytest.raises(ValueError, match="row 2.*first"):
        inspect_safety_record(reloaded)


@pytest.mark.parametrize(
    "field,value",
    [
        ("event_index", False),
        ("channel_id", "native:rim_x_pos"),
        ("onset_bracket_s", [0.002, 0.006]),
        ("landing_index", 0),
    ],
)
def test_inconsistent_event_even_when_terminal_and_manifest_agree(
    reloaded: Path, field: str, value: object
) -> None:
    rows = _history(reloaded)
    event = rows[-1]["events"][-1]
    event[field] = value
    manifest = _manifest(reloaded)
    manifest["assessment"]["events"][-1] = event
    _save(reloaded, manifest)
    _rehash(reloaded, rows)
    with pytest.raises(ValueError, match=rf"row 5.*{field}"):
        inspect_safety_record(reloaded)


def test_cannot_delay_a_first_report_by_omitting_its_row_history(
    reloaded: Path,
) -> None:
    rows = _history(reloaded)
    rows[1]["events"] = []
    _rehash(reloaded, rows)
    with pytest.raises(ValueError, match="row 2.*events"):
        inspect_safety_record(reloaded)


def test_initial_simultaneous_events_and_unresolved_zone_coverage(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    zones = (
        ExclusionZone("both", BoxGeometry((0, 0, -1), (0.01, 0.1, 0.1))),
        ExclusionZone("edge", BoxGeometry((0.0625, 0, -1), (0.0125, 0.1, 0.1))),
        ExclusionZone("thin", BoxGeometry((0.0502, 0, -1), (0.000001, 0.1, 0.1))),
    )
    result = inspect_safety_record(
        _record(tmp_path / "zones", monkeypatch, [row(0), row(1)], zones)
    )
    hazards = {h.hazard_id: h for h in result.hazards}
    assert len(hazards) == 9
    assert hazards["zone:both"].event_count == 2
    assert [e.channel_id for e in result.events if e.hazard_id == "zone:both"] == [
        "payload",
        "rigging",
    ]
    assert all(e.is_open and e.onset_bracket_s == (None, 0.0) for e in result.events)
    edge = hazards["zone:edge"]
    assert edge.violated and not edge.complete and edge.outcome == "violation"
    assert edge.exposure is not None
    assert edge.exposure.unresolved_duration_s == 0.002
    assert (edge.exposure.continuous_lower_s, edge.exposure.continuous_upper_s) == (
        0.0,
        0.002,
    )
    thin = hazards["zone:thin"]
    assert (
        thin.applicable
        and not thin.complete
        and not thin.violated
        and thin.outcome is None
    )
    speed = hazards["landing-normal"]
    assert speed.complete and not speed.applicable and speed.outcome is None
    assert speed.exposure is None and speed.observation_end_s == 0.0
    assert hazards["clearance"].observation_end_s == 0.002


@pytest.mark.parametrize(
    "field,value",
    [
        ("event_count", False),
        ("outcome", "violation"),
        ("violated", 0),
        ("complete", False),
        ("applicable", False),
        ("observation_end_s", 0.002),
        ("definition", "unknown"),
        ("unresolved_duration_s", 0.001),
        ("sampled_s", True),
        ("sampled_s", 0.002),
        ("continuous_s", 0.002),
        ("maximum_continuous_s", 0.002),
    ],
)
def test_rehashed_assessment_cannot_claim_inconsistent_coverage(
    run: Path, field: str, value: object
) -> None:
    manifest = _manifest(run)
    rows = _history(run)
    hazard = rows[-1]["assessments"][0]
    assert hazard["hazard_id"] == "clearance"
    (hazard if field in hazard else hazard["exposure"])[field] = value
    manifest["assessment"]["hazards"][0] = hazard
    _save(run, manifest)
    _rehash(run, rows)
    with pytest.raises(ValueError, match=field):
        inspect_safety_record(run)


@pytest.mark.parametrize("key", ["hazards", "events", "landings"])
def test_summary_must_agree_with_terminal_row(reloaded: Path, key: str) -> None:
    manifest = _manifest(reloaded)
    manifest["assessment"][key].pop()
    _save(reloaded, manifest)
    with pytest.raises(ValueError, match=key):
        inspect_safety_record(reloaded)


def test_missing_margin_throughout_cannot_look_clear(run: Path) -> None:
    rows = _history(run)
    for sample in rows:
        sample["margins"].pop()
    _rehash(run, rows)
    with pytest.raises(ValueError, match="margin channels"):
        inspect_safety_record(run)


def test_native_event_needs_candidates_even_without_load(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    points = contact_samples()[1].contacts
    assert points
    candidate = replace(points[0], surface="rim_x_neg", normal_force_n=0)
    run = _record(
        tmp_path / "candidate",
        monkeypatch,
        [row(0), replace(row(1), contacts=(candidate,))],
    )
    result = inspect_safety_record(run)
    assert not result.landings and result.events[0].channel_id == "native:rim_x_neg"
    rows = _history(run)
    rows[1]["contact"]["contacts"] = []
    _rehash(run, rows)
    with pytest.raises(ValueError, match="row 2.*candidate"):
        inspect_safety_record(run)


@pytest.mark.parametrize("fault", ["event_type", "preceding", "first_contact_points"])
def test_first_event_keeps_the_recorded_observation_context(
    reloaded: Path, fault: str
) -> None:
    rows = _history(reloaded)
    for sample in rows[1:]:
        sample["events"][0][fault] = {
            "event_type": "zone-entry",
            "preceding": None,
            "first_contact_points": [],
        }[fault]
    manifest = _manifest(reloaded)
    manifest["assessment"]["events"] = rows[-1]["events"]
    _save(reloaded, manifest)
    _rehash(reloaded, rows)
    with pytest.raises(ValueError, match=rf"row 2.*{fault}"):
        inspect_safety_record(reloaded)


def test_denied_landing_needs_a_forbidden_candidate(reloaded: Path) -> None:
    rows = _history(reloaded)
    rows[-1]["landings"][-1]["permitted"] = False
    manifest = _manifest(reloaded)
    manifest["assessment"]["landings"] = rows[-1]["landings"]
    _save(reloaded, manifest)
    _rehash(reloaded, rows)
    with pytest.raises(ValueError, match="row 5.*permitted"):
        inspect_safety_record(reloaded)


def test_inspect_actual_rim_recording(simulation_device: str, tmp_path: Path) -> None:
    from brics.examples.safety import safety_reference

    directory = tmp_path / "rim"
    recording.record_safety(
        safety_reference("rim", device=simulation_device), directory
    )
    result = inspect_safety_record(directory)
    assert result.task_outcome == "rim-strike"
    assert [
        (event.channel_id, event.time_s, event.reporting_time_s)
        for event in result.events
    ] == [
        ("payload:rim_x_neg", 0.460, 0.460),
        ("geometry:rim_x_neg", 0.510, 0.510),
        ("native:rim_x_neg", 0.510, 0.512),
    ]
    assert [h.hazard_id for h in result.hazards if h.violated] == [
        "clearance",
        "forbidden-contact",
    ]
    (landing,) = result.landings
    assert landing.surface == "rim_x_neg" and not landing.permitted
    assert landing.onset_bracket_s == (0.508, 0.510)


@pytest.mark.parametrize("value", [None, False, "unavailable"])
def test_applicable_margin_needs_a_measurement(run: Path, value: object) -> None:
    rows = _history(run)
    margin = rows[1]["margins"][0]
    assert margin["applicable"] and margin["available"]
    margin["value"] = value
    _rehash(run, rows)
    with pytest.raises(ValueError, match="row 2.*value"):
        inspect_safety_record(run)


def test_unloaded_rim_candidate_cannot_be_ignored(run: Path) -> None:
    points = contact_samples()[1].contacts
    assert points
    rows = _history(run)
    rows[1]["contact"]["contacts"] = [
        asdict(replace(points[0], surface="rim_x_neg", normal_force_n=0))
    ]
    _rehash(run, rows)
    with pytest.raises(ValueError, match="row 2.*applicable"):
        inspect_safety_record(run)
