"""Offline inspection of one completed placement safety recording."""

import csv
import hashlib
import json
import math
import re
import stat
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass, replace
from pathlib import Path
from sys import float_info
from typing import Any

from brics._placement_safety import _SURFACES
from brics.safety import METRIC_VERSION, SafetyExposure

type _Object = dict[str, Any]


@dataclass(frozen=True, slots=True)
class RecordedLanding:
    """First positive load for one surface after an unloaded or unavailable stage.

    The bracket ends at the nominal force time in seconds. Its start can be
    unknown. Phase and permission belong to this landing. Witness indices are
    local to the force stage and refer to pre-response relative point speeds.
    """

    index: int
    surface: str
    onset_bracket_s: tuple[float | None, float]
    reporting_time_s: float
    phase: str
    permitted: bool
    loaded_native_indices: tuple[int, ...]
    maximum_approaching_speed_m_s: float
    maximum_tangential_speed_m_s: float
    normal_witness_native_index: int
    tangential_witness_native_index: int


@dataclass(frozen=True, slots=True)
class SafetyRecord:
    """Recorded export, execution and task results on the original time grid.

    Times are seconds since the initial endpoint. The producer's code digest
    identifies the recorded build independently of the installed reader.
    """

    code_sha256: str
    status: str
    execution_status: str
    last_valid_step: int
    last_valid_time_s: float
    time_step_s: float
    task_outcome: str
    unobserved_remainder: bool
    landings: tuple[RecordedLanding, ...] = ()


def inspect_safety_record(directory: Path) -> SafetyRecord:
    """Check and summarise one ordinary completed schema 1 S0 placement run.

    Args:
        directory: Stable local run directory containing run.json and the
            original trajectory.jsonl and trajectory.csv as regular single-link
            files. Keep the directory and files unchanged during inspection.

    Returns:
        A detached immutable summary. Checks establish file consistency only.
        No engine runs and no files are written.

    Raises:
        TypeError: The directory argument is not a Path.
        OSError: A required file is missing or inaccessible.
        ValueError: Unsupported run, unsafe file type or inconsistent evidence.
    """
    if not isinstance(directory, Path):
        raise TypeError("directory must be a Path")
    if not stat.S_ISDIR(directory.lstat().st_mode):
        raise ValueError("Expected a local run directory, not a link")
    try:
        path = _regular(directory / "run.json")
    except FileNotFoundError as error:
        raise FileNotFoundError("Missing run.json (probes are unsupported)") from error
    with _at("run.json"):
        manifest = _decode(path.read_bytes())
        result = _summary(manifest)
        trajectory = _object(manifest["trajectory"], "trajectory")
        endpoint = _object(trajectory["endpoint_csv"], "endpoint_csv")
        _expect(trajectory, "path", "trajectory.jsonl")
        _expect(endpoint, "file", "trajectory.csv")

    history = _regular(directory / "trajectory.jsonl")
    physical = _regular(directory / "trajectory.csv")
    for path, spec in ((history, trajectory), (physical, endpoint)):
        with _at(path.name):
            _expect(spec, "sample_count", result.last_valid_step + 1)
            with path.open("rb") as stream:
                _expect(
                    spec, "sha256", hashlib.file_digest(stream, "sha256").hexdigest()
                )
    _check_endpoints(physical, result)
    return _check_history(history, result, manifest["assessment"])


def _regular(path: Path) -> Path:
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
        raise ValueError(f"{path.name} must be a regular file without links")
    return path


@contextmanager
def _at(location: str) -> Iterator[None]:
    try:
        yield
    except KeyError as error:
        raise ValueError(f"{location}: missing field {error}") from error
    except (ValueError, csv.Error) as error:
        raise ValueError(f"{location}: {error}") from error


def _unique(pairs: list[tuple[str, Any]]) -> _Object:
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("duplicate JSON key")
    return result


def _finite(text: str) -> float:
    value = float(text)
    if not math.isfinite(value):
        raise ValueError("non-finite JSON number")
    return value


def _decode(data: bytes) -> _Object:
    value = json.loads(
        data.decode("utf-8"),
        object_pairs_hook=_unique,
        parse_float=_finite,
        parse_constant=_finite,
    )
    return _object(value, "JSON record")


def _object(value: Any, name: str) -> _Object:
    if type(value) is not dict:
        raise ValueError(f"expected object for {name}")
    return value


def _number(data: _Object, key: str) -> float:
    value = data[key]
    if type(value) not in (int, float) or abs(value) > float_info.max:
        raise ValueError(f"invalid {key}")
    return value


def _expect(data: _Object, key: str, expected: object) -> None:
    value = data[key]
    if isinstance(expected, float):
        value = _number(data, key)
    elif type(value) is not type(expected):
        raise ValueError(f"invalid type for {key}")
    if value != expected:
        raise ValueError(f"inconsistent {key}, expected {expected!r}")


def _summary(manifest: _Object) -> SafetyRecord:
    for key, expected in (("schema_version", 1), ("scenario", "safety")):
        if type(manifest[key]) is not type(expected) or manifest[key] != expected:
            raise ValueError(f"unsupported {key}")
    status = manifest["status"]
    if status != "completed" or "partial_trajectory" in manifest:
        assessment = manifest.get("assessment")
        execution = (
            assessment.get("execution_status") if isinstance(assessment, dict) else None
        )
        raise ValueError(
            f"unsupported recording status {status!r} or partial export (execution {execution!r})"
        )
    assessment = _object(manifest["assessment"], "assessment")
    if assessment["execution_status"] != "completed":
        raise ValueError("unsupported execution_status")
    backend = _object(manifest["backend"], "backend")
    safety = _object(backend["safety"], "backend.safety")
    if safety["version"] != METRIC_VERSION:
        raise ValueError("unsupported safety version")
    _expect(safety, "geometry_revision", 2)
    exposure = safety["exposure"]
    if (
        not isinstance(exposure, str)
        or exposure.partition(";")[0] != SafetyExposure().definition
    ):
        raise ValueError("unsupported exposure definition")

    code = manifest["code_sha256"]
    if not isinstance(code, str) or not re.fullmatch("[0-9a-f]{64}", code):
        raise ValueError("invalid code_sha256")
    config = manifest
    for key in ("parameters", "contact", "wind", "actuation"):
        config = _object(config[key], key)
    steps = config["steps"]
    dt = _number(config, "time_step_s")
    if dt not in (0.001, 0.002):
        raise ValueError("unsupported time_step_s")
    if type(steps) is not int or not 0 <= steps <= 6 / dt:
        raise ValueError("invalid steps")
    _expect(assessment, "last_valid_step", steps)
    _expect(assessment, "last_valid_time_s", steps * dt)
    _expect(assessment, "unobserved_remainder", False)
    task = assessment["task_outcome"]
    if task not in ("seated", "rim-strike", "unsuccessful"):
        raise ValueError("invalid task_outcome")
    return SafetyRecord(
        code, status, assessment["execution_status"], steps, steps * dt, dt, task, False
    )


def _check_endpoints(path: Path, run: SafetyRecord) -> None:
    with path.open(encoding="utf-8", newline="") as stream, _at(path.name):
        rows = csv.reader(stream, strict=True)
        header = next(rows, [])
        if header[:2] != ["step_index", "time_s"] or len(set(header)) != len(header):
            raise ValueError("invalid step_index,time_s header")
        count = 0
        for row in rows:
            if count > run.last_valid_step:
                raise ValueError("extra data in CSV row count")
            expected = [str(count), str(count * run.time_step_s)]
            if len(row) != len(header) or row[:2] != expected:
                raise ValueError(f"invalid step_index or time_s at row {rows.line_num}")
            count += 1
        if count != run.last_valid_step + 1:
            raise ValueError("incomplete CSV row count")


def _objects(data: _Object, key: str) -> list[_Object]:
    items = data[key]
    if not isinstance(items, list) or not all(isinstance(item, dict) for item in items):
        raise ValueError(f"expected array of objects for {key}")
    return items


def _check_clocks(
    sample: _Object, contact: _Object, step: int, dt: float, previous: float
) -> float:
    wind = _object(contact["wind"], "wind")
    actuation = _object(wind["actuation"], "actuation")
    time = step * dt
    _expect(actuation, "step_index", step)
    _expect(actuation, "time_s", time)
    if not step:
        _expect(sample, "native_time_s", 0.0)
        for key in (
            "contacts",
            "contact_time_s",
            "native_contact_time_s",
            "native_time_step_s",
        ):
            _expect(contact, key, None)
        return 0.0

    _objects(contact, "contacts")
    _expect(contact, "contact_time_s", (step - 1) * dt)
    _expect(contact, "native_contact_time_s", previous)
    native = _number(sample, "native_time_s")
    if _number(contact, "native_time_step_s") <= 0:
        raise ValueError("invalid native_time_step_s")
    # The servo bounds each increment. A float32 clock can drift off the grid.
    if native <= previous or abs(native - previous - dt) > 1e-6 * max(1.0, time):
        raise ValueError("inconsistent native_time_s increment")
    return native


def _check_copy(value: object, original: object, name: str) -> None:
    # These are copies of the same writer objects. Python equality alone
    # would allow a Boolean in place of an index or measurement.
    if json.dumps(value, sort_keys=True) != json.dumps(original, sort_keys=True):
        raise ValueError(f"inconsistent {name}")


def _loaded(contact: _Object) -> dict[str, list[_Object]]:
    loaded: dict[str, list[_Object]] = {}
    indices: set[int] = set()
    for point in contact["contacts"] or ():
        index = point["native_index"]
        if type(index) is not int or index < 0 or index in indices:
            raise ValueError("invalid or duplicate native_index")
        indices.add(index)
        surface = point["surface"]
        if surface not in _SURFACES:
            raise ValueError("unknown contact surface")
        active = point["constraint_active"]
        force = _number(point, "normal_force_n")
        if type(active) is not bool or force < 0 or (force and not active):
            raise ValueError("invalid constraint_active or normal_force_n")
        if force > 0:
            loaded.setdefault(surface, []).append(point)
    return loaded


def _landing(
    item: _Object,
    index: int,
    surface: str,
    points: list[_Object],
    prior: _Object,
    step: int,
    dt: float,
) -> RecordedLanding:
    _expect(item, "version", METRIC_VERSION)
    _expect(item, "index", index)
    _expect(item, "surface", surface)
    _expect(item, "phase", prior["phase"])
    permitted = item["permitted"]
    if type(permitted) is not bool or (
        permitted and (surface != "seat" or not prior["seat_permission"])
    ):
        raise ValueError("inconsistent landing permitted flag")
    bracket = (prior["contact"]["contact_time_s"], (step - 1) * dt)
    _check_copy(item["onset_bracket_s"], bracket, "landing onset_bracket_s")
    _expect(item, "reporting_time_s", step * dt)
    points.sort(key=lambda p: p["native_index"])
    _check_copy(item["points"], points, "loaded points")
    # Maxima use different pre-response point measurements. Keep the first tie.
    normal = [max(0.0, -_number(p, "relative_normal_velocity_m_s")) for p in points]
    tangent = [_number(p, "tangential_speed_m_s") for p in points]
    if min(tangent) < 0:
        raise ValueError("negative tangential_speed_m_s")
    indices = tuple(p["native_index"] for p in points)
    n = indices[normal.index(max(normal))]
    t = indices[tangent.index(max(tangent))]
    _expect(item, "normal_witness_native_index", n)
    _expect(item, "tangential_witness_native_index", t)
    _expect(item, "maximum_approaching_speed_m_s", max(normal))
    _expect(item, "maximum_tangential_speed_m_s", max(tangent))
    return RecordedLanding(
        index,
        surface,
        bracket,
        step * dt,
        item["phase"],
        permitted,
        indices,
        max(normal),
        max(tangent),
        n,
        t,
    )


def _landings(
    sample: _Object, prior: _Object | None, step: int, dt: float
) -> list[RecordedLanding]:
    items = _objects(sample, "landings")
    previous = prior["landings"] if prior else []
    _check_copy(items[: len(previous)], previous, "landings history")
    loaded = _loaded(sample["contact"])
    was_loaded = _loaded(prior["contact"]) if prior else {}
    starts = [s for s in _SURFACES if s in loaded and s not in was_loaded]
    if len(items) != len(previous) + len(starts):
        raise ValueError("landings disagree with first positive loads")
    if not prior:
        return []
    return [
        _landing(items[i], i, surface, loaded[surface], prior, step, dt)
        for i, surface in enumerate(starts, len(previous))
    ]


def _check_history(path: Path, run: SafetyRecord, assessment: _Object) -> SafetyRecord:
    prior: _Object | None = None
    landings: list[RecordedLanding] = []
    count = 0
    previous = 0.0
    with path.open("rb") as stream:
        for line in stream:
            with _at(f"{path.name} row {count + 1}"):
                if count > run.last_valid_step:
                    raise ValueError("extra data in JSONL row count")
                sample = _decode(line)
                _expect(sample, "version", METRIC_VERSION)
                final = count == run.last_valid_step
                _expect(sample, "execution_status", "completed" if final else "running")
                contact = _object(sample["contact"], "contact")
                previous = _check_clocks(
                    sample, contact, count, run.time_step_s, previous
                )
                if not final:
                    _expect(contact, "outcome", "pending")
                if final and contact["outcome"] != run.task_outcome:
                    raise ValueError("task_outcome differs from final contact outcome")
                phase = sample["phase"]
                if phase not in ("landing", "approach", "relift", "dwell"):
                    raise ValueError("invalid phase")
                _expect(sample, "seat_permission", phase in ("landing", "dwell"))
                landings.extend(_landings(sample, prior, count, run.time_step_s))
                prior = sample
                count += 1
    if prior is None or count != run.last_valid_step + 1:
        raise ValueError(f"{path.name}: incomplete JSONL row count")
    with _at("run.json assessment"):
        _check_copy(assessment["landings"], prior["landings"], "final landings")
    return replace(run, landings=tuple(landings))
