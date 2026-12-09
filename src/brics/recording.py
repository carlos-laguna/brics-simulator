"""Persist a free-fall trajectory and an auditable success or failure record."""

import csv
import hashlib
import json
import os
import platform
import subprocess
from dataclasses import asdict
from datetime import UTC, datetime
from importlib.metadata import distributions
from pathlib import Path
from typing import Any

from brics.examples.free_fall import FreeFallConfig, simulate_free_fall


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
        FileExistsError: If output_dir already exists.
        OSError: If the output cannot be written.
        Exception: Original simulation failures, after recording their details.
    """
    record: dict[str, Any] = {
        "schema_version": 1,
        "scenario": "free-fall",
        "status": "running",
        "started_at_utc": _timestamp(),
        "parameters": asdict(config),
        "backend": {
            "engine": "newton",
            "solver": "SolverSemiImplicit",
            "sphere_radius_m": 0.1,
            "world_up_axis": "+Z",
            "ground_contact": False,
            "drag": False,
        },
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
    try:
        output_dir.mkdir(parents=True, exist_ok=False)
    except FileExistsError as error:
        raise FileExistsError(
            f"Output directory already exists: {output_dir}. Choose a new --output-dir."
        ) from error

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
        record["status"] = "failed"
        record.pop("trajectory", None)
        record["finished_at_utc"] = _timestamp()
        record["error"] = {"type": type(error).__name__, "message": str(error)}
        try:
            _write_record(record_path, record)
        except OSError as recording_error:
            # Preserve the original failure even if the output disk also fails.
            error.add_note(f"Could not update the failed run record: {recording_error}")
        raise
