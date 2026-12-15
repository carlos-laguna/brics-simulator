"""Persist trajectories and probe results as auditable success or failure records."""

import csv
import hashlib
import json
import os
import platform
import subprocess
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import asdict, fields
from datetime import UTC, datetime
from importlib.metadata import distributions
from pathlib import Path
from typing import Any

from brics.actuation_probe import (
    ActuationProbeConfig,
    ActuationProbeReport,
    run_actuation_probe,
)
from brics.contact_probe import (
    ContactProbeConfig,
    ContactProbeReport,
    run_contact_probe,
)
from brics.determinism import (
    DeterminismProbeConfig,
    DeterminismProbeReport,
    run_determinism_probe,
)
from brics.examples.actuation import (
    ActuationConfig,
    ActuationSample,
    simulate_actuation,
)
from brics.examples.actuation import (
    backend_description as actuation_backend_description,
)
from brics.examples.contact import ContactConfig, ContactSample, _recorded_contact
from brics.examples.contact import backend_description as contact_backend_description
from brics.examples.free_fall import (
    FreeFallConfig,
    backend_description,
    simulate_free_fall,
)
from brics.examples.pendulum import (
    PendulumConfig,
    PendulumSample,
    simulate_pendulum,
)
from brics.examples.pendulum import (
    backend_description as pendulum_backend_description,
)
from brics.examples.safety import _is_invalid_measurement, _SafetyScene
from brics.examples.safety import backend_description as safety_backend_description
from brics.examples.wind import WindConfig, WindSample, simulate_wind
from brics.examples.wind import backend_description as wind_backend_description
from brics.pendulum_probe import (
    PendulumProbeConfig,
    PendulumProbeReport,
    run_pendulum_probe,
)
from brics.safety import SafetyConfig, SafetySample
from brics.safety_probe import SafetyProbeConfig, SafetyProbeReport, run_safety_probe
from brics.wind_probe import WindProbeConfig, WindProbeReport, run_wind_probe


def _timestamp() -> str:
    return datetime.now(UTC).isoformat()


def _code_hash() -> str:
    # Hash the code actually imported, including wheel installs outside a checkout.
    root = Path(__file__).parent
    digest = hashlib.sha256()
    for path in sorted(root.rglob("*.py")):
        digest.update(path.relative_to(root).as_posix().encode())
        digest.update(b"\0")
        digest.update(path.read_bytes())
        digest.update(b"\0")
    return digest.hexdigest()


def _checked_metadata(details: dict[str, Any]) -> dict[str, Any]:
    """Reject unrecordable copies before attaching them to a failure record."""
    json.dumps(details, sort_keys=True, allow_nan=False)
    return details


def _write_record(path: Path, record: dict[str, Any]) -> None:
    # Replace a whole JSON document; an interrupted write cannot look completed.
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(
        json.dumps(record, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


def _device_details(device: str) -> dict[str, Any]:
    # Called only after successful simulation has loaded and selected the engine.
    import warp as wp

    selected = wp.get_device(device)
    details: dict[str, Any] = {"alias": str(selected), "name": selected.name}
    if selected.is_cuda:
        details["uuid"] = selected.uuid
        details["architecture"] = selected.arch
        details["cuda_driver_api_version"] = wp.get_cuda_driver_version()
        details["cuda_toolkit_version"] = wp.get_cuda_toolkit_version()
        # CUDA's API version is not the NVIDIA driver release. Keep both meanings.
        try:
            result = subprocess.run(
                [
                    "nvidia-smi",
                    "--query-gpu=index,uuid,name,driver_version",
                    "--format=csv,noheader",
                ],
                capture_output=True,
                text=True,
                check=True,
                timeout=5,
            )
            details["nvidia_smi_inventory"] = result.stdout.strip().splitlines()
        except (OSError, subprocess.SubprocessError):
            details["nvidia_smi_inventory"] = None
    return details


def _new_record(
    scenario: str, parameters: dict[str, Any], backend: dict[str, Any]
) -> dict[str, Any]:
    # The shared skeleton of every run record; see the free-fall example guide.
    # The backend realisation must come from the scene module that builds the
    # model, so no scenario can inherit another scene's provenance by default.
    return {
        "schema_version": 1,
        "scenario": scenario,
        "status": "running",
        "started_at_utc": _timestamp(),
        "parameters": parameters,
        "backend": backend,
        "code_sha256": _code_hash(),
        "environment": {
            "python": platform.python_version(),
            "platform": platform.platform(),
            "machine": platform.machine(),
            "packages": {
                item.metadata["Name"]: item.version
                for item in distributions()
                if item.metadata["Name"]
            },
            "container_image": os.environ.get("BRICS_CONTAINER_IMAGE"),
            "cuda_visible_devices": os.environ.get("CUDA_VISIBLE_DEVICES"),
        },
    }


def _create_output_dir(output_dir: Path) -> None:
    try:
        output_dir.mkdir(parents=True, exist_ok=False)
    except FileExistsError as error:
        raise FileExistsError(
            f"Output directory already exists: {output_dir}. Choose a new --output-dir."
        ) from error


@contextmanager
def _best_effort(error: Exception, operation: str) -> Iterator[None]:
    """Keep an ordinary recovery error as context on the original exception."""
    try:
        yield
    except Exception as secondary:  # noqa: BLE001 -- never replace the primary failure
        error.add_note(
            f"Could not {operation}: {type(secondary).__name__}: {secondary}"
        )


def _record_failure(
    record: dict[str, Any], record_path: Path, error: Exception, result_key: str
) -> None:
    record["status"] = "failed"
    record.pop(result_key, None)
    record["error"] = {"type": type(error).__name__}
    with _best_effort(error, "write the full failure record"):
        record["error"]["message"] = str(error)
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
        return

    # One bounded attempt without optional native/device or probe metadata.
    # Keep assessed evidence independent of those potentially invalid copies.
    keys = (
        "schema_version",
        "scenario",
        "status",
        "started_at_utc",
        "finished_at_utc",
        "error",
    )
    reduced = {key: record[key] for key in keys if key in record}
    for key in ("parameters", "assessment", "partial_trajectory"):
        if key in record:
            with _best_effort(error, f"retain {key} in the reduced failure record"):
                reduced[key] = _checked_metadata(record[key])
    with _best_effort(error, "write the reduced failure record"):
        _write_record(record_path, reduced)


def record_free_fall(config: FreeFallConfig, output_dir: Path) -> None:
    """Run free fall and write ``trajectory.csv`` and ``run.json`` in a new directory.

    The JSON status is ``running`` until both outputs are complete. Simulation
    failures are recorded as ``failed`` and re-raised; no partial trajectory is
    returned. Existing directories are never reused. Interrupted processes can
    leave a ``running`` record, which must not be interpreted as success.

    Args:
        config: Validated physical inputs and requested execution device.
            Dependency and device availability are checked during simulation.
        output_dir: New directory for the CSV trajectory and JSON run record.
            Missing parents are created. Relative paths are resolved from the
            current working directory.

    Raises:
        TypeError: If config is not a FreeFallConfig.
        FileExistsError: If output_dir already exists.
        OSError: If the output cannot be written.
        Exception: Original simulation failures, after recording their details.
    """
    if not isinstance(config, FreeFallConfig):
        raise TypeError("config must be a FreeFallConfig")
    record = _new_record("free-fall", asdict(config), backend_description())
    _create_output_dir(output_dir)
    record_path = output_dir / "run.json"
    _write_record(record_path, record)
    try:
        samples = simulate_free_fall(**asdict(config))
        record["environment"]["device"] = _device_details(config.device)
        temporary = output_dir / "trajectory.csv.tmp"
        with temporary.open("x", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_s", "height_m", "velocity_z_m_s"])
            writer.writerows(
                (sample.time_s, sample.height_m, sample.velocity_z_m_s)
                for sample in samples
            )
        trajectory = output_dir / "trajectory.csv"
        temporary.replace(trajectory)
        record["trajectory"] = {
            "file": trajectory.name,
            "sample_count": len(samples),
            "sha256": hashlib.sha256(trajectory.read_bytes()).hexdigest(),
        }
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
    except Exception as error:
        _record_failure(record, record_path, error, result_key="trajectory")
        raise


def record_determinism_probe(
    config: DeterminismProbeConfig, output_dir: Path
) -> DeterminismProbeReport:
    """Run the determinism probe and write ``probe.json`` in a new directory.

    A detected non-determinism is a completed probe with ``passed: false`` and
    recorded worst-case differences, not an execution failure. The JSON status
    is ``running`` until the results are complete; engine, device and numerical
    failures are recorded as ``failed`` and re-raised. Existing directories are
    never reused, and an interrupted ``running`` record is not a result.

    Args:
        config: Validated probe settings. Dependency and device availability
            are checked while the probe runs.
        output_dir: New directory for the JSON probe record. Missing parents
            are created; relative paths resolve from the working directory.

    Returns:
        The probe report, so callers can act on ``passed``.

    Raises:
        TypeError: If config is not a DeterminismProbeConfig.
        FileExistsError: If output_dir already exists.
        OSError: If the output cannot be written.
        Exception: Original probe failures, after recording their details.
    """
    if not isinstance(config, DeterminismProbeConfig):
        raise TypeError("config must be a DeterminismProbeConfig")
    # The probe runs the free-fall scene, so it records that scene's backend.
    record = _new_record("free-fall-determinism", asdict(config), backend_description())
    record["probe"] = {
        "checks": ["replay", "restore"],
        "compared_fields": ["height_m", "velocity_z_m_s"],
        "restore_source": "recorded sample at snapshot_step",
        "batch_invariance": "not applicable: no parallel execution in this scenario",
    }
    _create_output_dir(output_dir)
    record_path = output_dir / "probe.json"
    _write_record(record_path, record)
    try:
        report = run_determinism_probe(config)
        record["environment"]["device"] = _device_details(config.device)
        record["results"] = {
            "passed": report.passed,
            "replay": {**asdict(report.replay), "identical": report.replay.identical},
            "restore": {
                **asdict(report.restore),
                "identical": report.restore.identical,
            },
        }
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
        return report
    except Exception as error:
        _record_failure(record, record_path, error, result_key="results")
        raise


def record_pendulum(config: PendulumConfig, output_dir: Path) -> None:
    """Record a pendulum run using the existing CSV/JSON success/failure protocol.

    Pose and velocity columns describe endpoints. Native tension columns refer
    to the preceding interval's input stage; both are empty initially because
    no force has been evaluated. See the pendulum guide for column definitions.
    Simulation failures are recorded and re-raised without a partial trajectory.
    Interrupted ``running`` records must not be interpreted as completed runs.

    Args:
        config: Validated suspension inputs and explicit execution device.
        output_dir: New directory for trajectory.csv and run.json; missing
            parents are created and relative paths resolve from the working
            directory. Existing directories are never reused.

    Raises:
        TypeError: If config is not a PendulumConfig.
        FileExistsError: If output_dir already exists.
        OSError: If outputs cannot be written.
        Exception: Original simulation errors, after recording their details.
    """
    backend = pendulum_backend_description(config)
    record = _new_record("pendulum", asdict(config), backend)
    _create_output_dir(output_dir)
    record_path = output_dir / "run.json"
    _write_record(record_path, record)
    try:
        samples = simulate_pendulum(config)
        record["environment"]["device"] = _device_details(config.device)
        record["trajectory"] = _write_pendulum_trajectory(
            output_dir, "trajectory", samples
        )
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
    except Exception as error:
        _record_failure(record, record_path, error, result_key="trajectory")
        raise


def _write_pendulum_trajectory(
    output_dir: Path,
    name: str,
    samples: Sequence[PendulumSample],
) -> dict[str, Any]:
    """Write the shared suspension CSV schema and return its evidence descriptor."""
    temporary = output_dir / f"{name}.csv.tmp"
    with temporary.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "step_index",
                "time_s",
                "position_x_world_m",
                "position_y_world_m",
                "position_z_world_m",
                "rotation_w_world",
                "rotation_x_world",
                "rotation_y_world",
                "rotation_z_world",
                "velocity_x_world_m_s",
                "velocity_y_world_m_s",
                "velocity_z_world_m_s",
                "angular_velocity_x_world_rad_s",
                "angular_velocity_y_world_rad_s",
                "angular_velocity_z_world_rad_s",
                "line_length_m",
                "tension_n",
                "tension_time_s",
                "geometry_state",
                "loading_state",
            ]
        )
        writer.writerows(
            (
                sample.step_index,
                sample.time_s,
                *sample.position_world_m,
                *sample.rotation_world_wxyz,
                *sample.velocity_world_m_s,
                *sample.angular_velocity_world_rad_s,
                sample.line_length_m,
                sample.tension_n,
                sample.tension_time_s,
                sample.geometry_state,
                sample.loading_state,
            )
            for sample in samples
        )
    trajectory = output_dir / f"{name}.csv"
    temporary.replace(trajectory)
    return {
        "file": trajectory.name,
        "sample_count": len(samples),
        "sha256": hashlib.sha256(trajectory.read_bytes()).hexdigest(),
    }


def record_pendulum_probe(
    config: PendulumProbeConfig,
    output_dir: Path,
) -> PendulumProbeReport:
    """Record separate suspension replay/restore outcomes and three raw CSVs.

    Args:
        config: Validated original scene, capture boundary and destination mode.
        output_dir: New directory; existing directories are never overwritten.

    Returns:
        The plain probe report. Differences produce completed/passed=False;
        execution or non-finite results produce failed records and are re-raised.

    Raises:
        TypeError: For an incorrect config, before any output or engine work.
        OSError: For output failures, preserving the running/failed lifecycle.
        Exception: Original engine or comparison failure after recording details.
    """
    if not isinstance(config, PendulumProbeConfig):
        raise TypeError("config must be a PendulumProbeConfig")
    record = _new_record(
        "pendulum-determinism",
        asdict(config),
        pendulum_backend_description(config.scene),
    )
    record["probe"] = {
        "checks": ["replay", "restore"],
        "capture_step": config.snapshot_step,
        "capture_time_s": config.snapshot_step * config.scene.time_step_s,
        "continuation_steps": config.scene.steps - config.snapshot_step,
        "comparison": "exact numerical equality of every public field; no bitwise claim",
        "quaternion": "scalar-first components including sign; dimensionless",
        "times": "absolute endpoint and preceding force-stage seconds; no rebasing",
        "transitions": "geometry endpoint and available loading force-stage brackets; one-step resolution",
        "batch_invariance": "not applicable: no batched execution",
    }
    _create_output_dir(output_dir)
    record_path = output_dir / "probe.json"
    _write_record(record_path, record)
    try:
        report = run_pendulum_probe(config)
        record["environment"]["device"] = _device_details(config.scene.device)
        record["checkpoint"] = report.checkpoint
        record["trajectories"] = {
            name: _write_pendulum_trajectory(output_dir, name, samples)
            for name, samples in (
                ("reference", report.reference_samples),
                ("replay", report.replay_samples),
                ("restored", report.restored_samples),
            )
        }
        record["results"] = {
            "passed": report.passed,
            "replay": {**asdict(report.replay), "identical": report.replay.identical},
            "restore": {
                **asdict(report.restore),
                "identical": report.restore.identical,
            },
        }
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
        return report
    except Exception as error:
        _record_failure(record, record_path, error, result_key="results")
        raise


def record_actuation(config: ActuationConfig, output_dir: Path) -> None:
    """Record a actuation run using the existing CSV/JSON success/failure protocol.

    Pose and velocity columns describe endpoints. Native tension columns refer
    to the preceding interval's input stage; both are empty initially because
    no force has been evaluated. See the actuation guide for column definitions.
    Simulation failures are recorded and re-raised without a partial trajectory.
    Interrupted ``running`` records must not be interpreted as completed runs.

    Args:
        config: Validated actuation inputs and explicit execution device.
        output_dir: New directory for trajectory.csv and run.json; missing
            parents are created and relative paths resolve from the working
            directory. Existing directories are never reused.

    Raises:
        TypeError: If config is not a ActuationConfig.
        FileExistsError: If output_dir already exists.
        OSError: If outputs cannot be written.
        Exception: Original simulation errors, after recording their details.
    """
    backend = actuation_backend_description(config)
    record = _new_record("actuation", asdict(config), backend)
    _create_output_dir(output_dir)
    record_path = output_dir / "run.json"
    _write_record(record_path, record)
    try:
        samples = simulate_actuation(config)
        record["environment"]["device"] = _device_details(config.device)
        record["trajectory"] = _write_actuation_trajectory(
            output_dir, "trajectory", samples
        )
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
    except Exception as error:
        _record_failure(record, record_path, error, result_key="trajectory")
        raise


def _write_actuation_trajectory(
    output_dir: Path,
    name: str,
    samples: Sequence[ActuationSample],
) -> dict[str, Any]:
    """Write every plain servo observation without rounding; None stays empty."""
    return _write_jointed_trajectory(output_dir, name, samples)


def _write_jointed_trajectory(
    output_dir: Path,
    name: str,
    samples: Sequence[ActuationSample] | Sequence[WindSample],
) -> dict[str, Any]:
    """Flatten the two jointed scene records, retaining empty unavailable vectors."""
    is_wind = isinstance(samples[0], WindSample)
    names = [item.name for item in fields(ActuationSample)]
    vector_names = {
        "position_world_m",
        "rotation_world_wxyz",
        "velocity_world_m_s",
        "angular_velocity_world_rad_s",
        "anchor_position_world_m",
        "anchor_velocity_world_m_s",
    }
    wind_names = (
        [f.name for f in fields(WindSample) if f.name != "actuation"] if is_wind else []
    )
    names += wind_names
    vector_names.update(n for n in wind_names if "_world_" in n)
    vectors = {}
    for key in vector_names:
        if key == "rotation_world_wxyz":
            vectors[key] = [f"rotation_{axis}_world" for axis in "wxyz"]
        else:
            stem, unit = key.rsplit("_world_", 1)
            vectors[key] = [f"{stem}_{axis}_world_{unit}" for axis in "xyz"]
    temporary = output_dir / f"{name}.csv.tmp"
    with temporary.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [column for name in names for column in vectors.get(name, [name])]
        )
        for sample in samples:
            row: list[Any] = []
            for field_name in names:
                owner = (
                    sample.actuation
                    if isinstance(sample, WindSample) and field_name not in wind_names
                    else sample
                )
                value = getattr(owner, field_name)
                row.extend(
                    value
                    if isinstance(value, tuple)
                    else [None] * len(vectors[field_name])
                    if value is None and field_name in vectors
                    else [value]
                )
            writer.writerow(row)
    trajectory = temporary.with_suffix("")
    temporary.replace(trajectory)
    return {
        "file": trajectory.name,
        "sample_count": len(samples),
        "sha256": hashlib.sha256(trajectory.read_bytes()).hexdigest(),
    }


def record_actuation_probe(
    config: ActuationProbeConfig,
    output_dir: Path,
) -> ActuationProbeReport:
    """Record separate actuation replay/restore outcomes and three raw CSVs.

    Args:
        config: Validated original scene, capture boundary and destination mode.
        output_dir: New directory; existing directories are never overwritten.

    Returns:
        The plain probe report. Differences produce completed/passed=False;
        execution or non-finite results produce failed records and are re-raised.

    Raises:
        TypeError: For an incorrect config, before any output or engine work.
        OSError: For output failures, preserving the running/failed lifecycle.
        Exception: Original engine or comparison failure after recording details.
    """
    if not isinstance(config, ActuationProbeConfig):
        raise TypeError("config must be a ActuationProbeConfig")
    record = _new_record(
        "actuation-determinism",
        asdict(config),
        actuation_backend_description(config.scene),
    )
    record["probe"] = {
        "checks": ["replay", "restore"],
        "capture_step": config.snapshot_step,
        "capture_time_s": config.snapshot_step * config.scene.time_step_s,
        "continuation_steps": config.scene.steps - config.snapshot_step,
        "comparison": "exact numerical equality of every public field; no bitwise claim",
        "quaternion": "scalar-first components including sign; dimensionless",
        "times": "absolute endpoint, command, actuator and tendon force-stage seconds; no rebasing",
        "transitions": "geometry, loading, schedule, speed saturation, effort saturation and joint-limit brackets; one-step resolution",
        "batch_invariance": "not applicable: no batched execution",
    }
    _create_output_dir(output_dir)
    record_path = output_dir / "probe.json"
    _write_record(record_path, record)
    try:
        report = run_actuation_probe(config)
        record["environment"]["device"] = _device_details(config.scene.device)
        record["checkpoint"] = report.checkpoint
        record["trajectories"] = {
            name: _write_actuation_trajectory(output_dir, name, samples)
            for name, samples in (
                ("reference", report.reference_samples),
                ("replay", report.replay_samples),
                ("restored", report.restored_samples),
            )
        }
        record["results"] = {
            "passed": report.passed,
            "replay": {**asdict(report.replay), "identical": report.replay.identical},
            "restore": {
                **asdict(report.restore),
                "identical": report.restore.identical,
            },
        }
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
        return report
    except Exception as error:
        _record_failure(record, record_path, error, result_key="results")
        raise


def record_wind(config: WindConfig, output_dir: Path) -> None:
    """Record a wind run using the existing CSV/JSON success/failure protocol.

    Pose and velocity columns describe endpoints, including the initial state.
    Wind and native force columns describe the preceding interval's input stage
    and are empty initially because no interval has been evaluated. See the wind
    guide for column definitions.
    Simulation failures are recorded and re-raised without a partial trajectory.
    Interrupted ``running`` records must not be interpreted as completed runs.

    Args:
        config: Validated wind inputs and explicit execution device.
        output_dir: New directory for trajectory.csv and run.json; missing
            parents are created and relative paths resolve from the working
            directory. Existing directories are never reused.

    Raises:
        TypeError: If config is not a WindConfig.
        FileExistsError: If output_dir already exists.
        OSError: If outputs cannot be written.
        Exception: Original simulation errors, after recording their details.
    """
    backend = wind_backend_description(config)
    record = _new_record("wind", asdict(config), backend)
    _create_output_dir(output_dir)
    record_path = output_dir / "run.json"
    _write_record(record_path, record)
    try:
        samples = simulate_wind(config)
        record["environment"]["device"] = _device_details(config.actuation.device)
        record["trajectory"] = _write_jointed_trajectory(
            output_dir, "trajectory", samples
        )
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
    except Exception as error:
        _record_failure(record, record_path, error, result_key="trajectory")
        raise


def record_wind_probe(
    config: WindProbeConfig,
    output_dir: Path,
) -> WindProbeReport:
    """Record separate wind replay/restore outcomes and three raw CSVs.

    Args:
        config: Validated original scene, capture boundary and destination mode.
        output_dir: New directory; existing directories are never overwritten.

    Returns:
        The plain probe report. Differences produce completed/passed=False;
        execution or non-finite results produce failed records and are re-raised.

    Raises:
        TypeError: For an incorrect config, before any output or engine work.
        OSError: For output failures, preserving the running/failed lifecycle.
        Exception: Original engine or comparison failure after recording details.
    """
    if not isinstance(config, WindProbeConfig):
        raise TypeError("config must be a WindProbeConfig")
    record = _new_record(
        "wind-determinism",
        asdict(config),
        wind_backend_description(config.scene),
    )
    record["probe"] = {
        "checks": ["replay", "restore"],
        "capture_step": config.snapshot_step,
        "capture_time_s": config.snapshot_step * config.scene.actuation.time_step_s,
        "continuation_steps": config.scene.actuation.steps - config.snapshot_step,
        "comparison": "exact numerical equality of every public field; no bitwise claim",
        "quaternion": "scalar-first components including sign; dimensionless",
        "times": "absolute endpoint, command, actuator, tendon, wind/native force and application-point seconds; no rebasing",
        "transitions": "geometry, loading, schedule, speed saturation, effort saturation joint-limit and wind-phase brackets; one-step resolution",
        "batch_invariance": "not applicable: no batched execution",
    }
    _create_output_dir(output_dir)
    record_path = output_dir / "probe.json"
    _write_record(record_path, record)
    try:
        report = run_wind_probe(config)
        record["environment"]["device"] = _device_details(config.scene.actuation.device)
        record["checkpoint"] = report.checkpoint
        record["trajectories"] = {
            name: _write_jointed_trajectory(output_dir, name, samples)
            for name, samples in (
                ("reference", report.reference_samples),
                ("replay", report.replay_samples),
                ("restored", report.restored_samples),
            )
        }
        record["results"] = {
            "passed": report.passed,
            "replay": {**asdict(report.replay), "identical": report.replay.identical},
            "restore": {
                **asdict(report.restore),
                "identical": report.restore.identical,
            },
        }
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(record_path, record)
        return report
    except Exception as error:
        _record_failure(record, record_path, error, result_key="results")
        raise


def _write_contact_trajectory(
    output_dir: Path, name: str, samples: Sequence[ContactSample]
) -> dict[str, Any]:
    """Write every endpoint and raw variable-length force interval without flattening."""
    from brics.examples.contact import _check_finite

    path = output_dir / f"{name}.jsonl"
    with path.open("x", encoding="utf-8") as stream:
        for sample in samples:
            row = asdict(sample)
            _check_finite(row)
            stream.write(json.dumps(row, allow_nan=False, sort_keys=True) + "\n")
    return {
        "path": path.name,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "sample_count": len(samples),
        "format": "one complete ContactSample per line; null unavailable, [] available empty",
        "endpoint_csv": _write_jointed_trajectory(
            output_dir, name, [s.wind for s in samples]
        ),
        "final_outcome": samples[-1].outcome,
    }


def record_contact(config: ContactConfig, output_dir: Path) -> None:
    """Record complete box/tray configuration, native construction and raw intervals.

    Args:
        config: Immutable original contact, servo and wind inputs.
        output_dir: New directory for run.json, trajectory.jsonl and endpoint CSV.

    Raises:
        TypeError: For invalid configuration before output or engine side effects.
        OSError: For an existing directory or output failure.
        Exception: Original execution error, retained in the failed record.

    A valid rim strike completes with an unsuccessful task outcome. Interrupted
    running records are incomplete; no partial trajectory is advertised as complete.
    """
    backend = contact_backend_description(config)
    record = _new_record("contact", asdict(config), backend)
    _create_output_dir(output_dir)
    path = output_dir / "run.json"
    _write_record(path, record)
    try:
        samples, construction = _recorded_contact(config)
        record["construction"] = construction
        record["environment"]["device"] = _device_details(config.wind.actuation.device)
        record["trajectory"] = _write_contact_trajectory(
            output_dir, "trajectory", samples
        )
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(path, record)
    except Exception as error:
        _record_failure(record, path, error, result_key="trajectory")
        raise


def record_contact_probe(
    config: ContactProbeConfig, output_dir: Path
) -> ContactProbeReport:
    """Record separate replay/restore reports and all three complete trajectories.

    Args:
        config: Original episode, capture boundary and destination history choice.
        output_dir: New directory; existing outputs are never overwritten.

    Returns:
        Plain comparison report. A mismatch completes with passed=False; execution
        and non-finite data fail with the original exception. JSONL retains zero
        contacts, availability, stage times, open events and the captured row once.
    """
    if not isinstance(config, ContactProbeConfig):
        raise TypeError("config must be a ContactProbeConfig")
    record = _new_record(
        "contact-determinism", asdict(config), contact_backend_description(config.scene)
    )
    record["probe"] = {
        "checks": ["replay", "restore"],
        "comparison": "exact same-environment numerical equality of every nested field; no bitwise or portability claim",
        "capture_step": config.snapshot_step,
        "continuation_steps": config.scene.wind.actuation.steps - config.snapshot_step,
        "timing": "absolute endpoint and preceding force-stage clocks; captured interval counted once",
    }
    _create_output_dir(output_dir)
    path = output_dir / "probe.json"
    _write_record(path, record)
    try:
        report = run_contact_probe(config)
        if report.restoration_evidence is not None:
            record["restoration_evidence"] = asdict(report.restoration_evidence)
        record["environment"]["device"] = _device_details(
            config.scene.wind.actuation.device
        )
        record["checkpoint"] = report.checkpoint
        record["construction"] = report.checkpoint["construction"]
        record["trajectories"] = {
            name: _write_contact_trajectory(output_dir, name, samples)
            for name, samples in (
                ("reference", report.reference_samples),
                ("replay", report.replay_samples),
                ("restored", report.restored_samples),
            )
        }
        record["results"] = {
            "passed": report.passed,
            "replay": {**asdict(report.replay), "identical": report.replay.identical},
            "restore": {
                **asdict(report.restore),
                "identical": report.restore.identical,
            },
        }
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(path, record)
        return report
    except Exception as error:
        _record_failure(record, path, error, result_key="results")
        raise


def _write_safety_trajectory(
    output_dir: Path, name: str, samples: Sequence[SafetySample]
) -> dict[str, Any]:
    """Preserve every nested physical/evaluator record, including unavailable data."""
    from brics.examples.contact import _check_finite

    path = output_dir / f"{name}.jsonl"
    with path.open("x", encoding="utf-8") as stream:
        for sample in samples:
            row = asdict(sample)
            _check_finite(row)
            stream.write(json.dumps(row, allow_nan=False, sort_keys=True) + "\n")
    return {
        "path": path.name,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "sample_count": len(samples),
        "format": "one complete SafetySample per line; null unavailable, [] available empty; prefix events and exposure retained",
        "endpoint_csv": _write_jointed_trajectory(
            output_dir, name, [s.contact.wind for s in samples]
        ),
    }


def _safety_assessment(
    sample: SafetySample, failure_status: str | None = None
) -> dict[str, Any]:
    # Only the evaluator knows which hazards are complete, including at step zero.
    completed = sample.execution_status == "completed"
    return {
        "execution_status": "completed" if completed else failure_status or "failed",
        "last_valid_step": sample.contact.wind.actuation.step_index,
        "last_valid_time_s": sample.contact.wind.actuation.time_s,
        "task_outcome": sample.contact.outcome,
        "hazards": [asdict(a) for a in sample.assessments],
        "events": [asdict(e) for e in sample.events],
        "landings": [asdict(e) for e in sample.landings],
        "unobserved_remainder": not completed,
    }


def record_safety(config: SafetyConfig, output_dir: Path) -> None:
    """Record a complete S0 episode or its last valid assessed prefix on failure.

    A failed recording can contain a completed execution. The last assessed
    sample determines task outcome, hazard coverage and observed history.
    Recovery advertises a file pair only after both files have been hashed.
    An interrupted or unwritable run may have no final manifest.

    Args:
        config: Original physical profiles, total budget and hazard declarations.
        output_dir: New directory for run.json, full JSONL and physical endpoint CSV.

    Raises:
        TypeError: For the wrong configuration type before output or engine work.
        FileExistsError: If the directory already exists.
        Exception: The original execution, measurement or output error. Secondary
            recovery failures are attached as exception notes.
    """
    backend = safety_backend_description(config)
    record = _new_record("safety", asdict(config), backend)
    _create_output_dir(output_dir)
    path = output_dir / "run.json"
    scene = None
    try:
        _write_record(path, record)
        scene = _SafetyScene(config)
        record["construction"] = _checked_metadata(scene.native_description())
        record["environment"]["device"] = _checked_metadata(
            _device_details(config.contact.wind.actuation.device)
        )
        samples = scene.advance_safety(config.contact.wind.actuation.steps)
        record["assessment"] = _safety_assessment(samples[-1])
        record["trajectory"] = _write_safety_trajectory(
            output_dir, "trajectory", samples
        )
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(path, record)
    except Exception as error:
        if "trajectory" in record:
            # The complete pair was written and hashed before the manifest failed.
            record["partial_trajectory"] = record.pop("trajectory")
        elif scene is not None:
            if "assessment" not in record:
                with _best_effort(error, "summarise the last assessment"):
                    record["assessment"] = _safety_assessment(
                        scene.history[-1], scene.failure_status
                    )
            with _best_effort(error, "write the last valid safety prefix"):
                record["partial_trajectory"] = _write_safety_trajectory(
                    output_dir, "partial", scene.history
                )
        else:
            record["assessment"] = {
                "execution_status": "invalid run"
                if _is_invalid_measurement(error)
                else "failed",
                "last_valid_step": None,
                "hazards": None,
                "unobserved_remainder": True,
            }
        _record_failure(record, path, error, result_key="trajectory")
        raise


def record_safety_probe(
    config: SafetyProbeConfig, output_dir: Path
) -> SafetyProbeReport:
    """Record separate exact replay/restore reports and complete S0 trajectories.

    Args:
        config: Original declarations, absolute capture and destination history.
        output_dir: New directory; an existing directory is never overwritten.

    A comparison mismatch completes with passed=False. Execution or invalid data
    raises and records failure. Snapshot metadata is not a persistent checkpoint.
    """
    if not isinstance(config, SafetyProbeConfig):
        raise TypeError("config must be a SafetyProbeConfig")
    record = _new_record(
        "safety-determinism", asdict(config), safety_backend_description(config.scene)
    )
    record["probe"] = {
        "checks": ["replay", "restore"],
        "comparison": "exact same-environment numerical equality of every physical/evaluator field; captured boundary counted once",
        "capture_step": config.snapshot_step,
        "continuation_steps": config.scene.contact.wind.actuation.steps
        - config.snapshot_step,
    }
    _create_output_dir(output_dir)
    path = output_dir / "probe.json"
    _write_record(path, record)
    try:
        report = run_safety_probe(config)
        if report.restoration_evidence is not None:
            record["restoration_evidence"] = asdict(report.restoration_evidence)
        record["environment"]["device"] = _device_details(
            config.scene.contact.wind.actuation.device
        )
        record["checkpoint"] = report.checkpoint
        record["construction"] = report.checkpoint["construction"]
        record["trajectories"] = {
            name: _write_safety_trajectory(output_dir, name, samples)
            for name, samples in (
                ("reference", report.reference_samples),
                ("replay", report.replay_samples),
                ("restored", report.restored_samples),
            )
        }
        record["results"] = {
            "passed": report.passed,
            "replay": {**asdict(report.replay), "identical": report.replay.identical},
            "restore": {
                **asdict(report.restore),
                "identical": report.restore.identical,
            },
        }
        record["status"] = "completed"
        record["finished_at_utc"] = _timestamp()
        _write_record(path, record)
        return report
    except Exception as error:
        _record_failure(record, path, error, result_key="results")
        raise
