"""Run the predeclared suspension spike inside the pinned Isaac container."""

import argparse
import hashlib
import importlib.metadata
import math
import os
import platform
import statistics
import subprocess
import time
import traceback
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from .analysis import compare, estimate_period_s, force_summary, write_json


def _cases() -> list[dict[str, Any]]:
    cases = []
    for step_s in (0.004, 0.002, 0.001):
        for name, duration_s, position, velocity in (
            ("hang", 2.0, (0.0, 0.0, -1.0), (0.0, 0.0, 0.0)),
            (
                "swing",
                6.0,
                (math.sin(0.05), 0.0, -math.cos(0.05)),
                (0.0, 0.0, 0.0),
            ),
            ("retension", 1.0, (0.0, 0.0, -0.8), (0.0, 0.0, 0.0)),
            ("unload", 1.0, (0.0, 0.0, -1.0), (0.0, 0.0, 1.0)),
        ):
            cases.append(
                {
                    "name": name,
                    "duration_s": duration_s,
                    "time_step_s": step_s,
                    "inputs": {
                        "position_world_m": position,
                        "velocity_world_m_s": velocity,
                    },
                }
            )
    for name, duration_s, inputs in (
        (
            "slack_up",
            0.05,
            {"position_world_m": (0, 0, -0.8), "velocity_world_m_s": (0, 0, 1)},
        ),
        (
            "slack_down",
            0.05,
            {"position_world_m": (0, 0, -0.8), "velocity_world_m_s": (0, 0, -1)},
        ),
        ("reverse_gravity", 0.1, {"gravity_z_m_s2": 9.81}),
        ("moving_anchor", 2.0, {"anchor_velocity_z_m_s": -0.05}),
    ):
        cases.append(
            {
                "name": name,
                "duration_s": duration_s,
                "time_step_s": 0.002,
                "inputs": {
                    "position_world_m": (0.0, 0.0, -1.0),
                    "velocity_world_m_s": (0.0, 0.0, 0.0),
                    **inputs,
                },
            }
        )
    return cases


def _trajectory(factory: Any, device: str, case: dict) -> tuple[list[dict], dict]:
    candidate = factory(device=device, **case["inputs"])
    dt = case["time_step_s"]
    steps = round(case["duration_s"] / dt)
    samples = []
    for index in range(steps + 1):
        if index:
            candidate.step(dt)
        try:
            sample = candidate.observe()
            sample["time_s"] = index * dt
            sample["force_time_s"] = (index - 1) * dt if index else None
            # Validate all recorded components, including orientation and force.
            compare([sample], [sample])
        except Exception as error:
            error.add_note(f"Failed sample {index}; last finite sample: {samples[-1:]}")
            raise
        samples.append(sample)
    return samples, candidate.metadata()


def _metrics(samples: list[dict], case: dict, metadata: dict) -> dict:
    dt = case["time_step_s"]
    lengths = [
        math.dist(row["position_world_m"], row["anchor_position_world_m"])
        for row in samples
    ]
    angles = [
        math.atan2(
            row["position_world_m"][0] - row["anchor_position_world_m"][0],
            row["anchor_position_world_m"][2] - row["position_world_m"][2],
        )
        for row in samples
    ]
    forces = [row["line_force_n"] for row in samples]
    summary = force_summary(forces)
    result: dict[str, Any] = {
        "max_extension_m": max(lengths) - 1.0,
        "minimum_length_m": min(lengths),
        "force": summary,
        "tension_impulse_n_s": (
            sum(forces[1:]) * dt
            if len(forces) > 1 and all(force is not None for force in forces[1:])
            else None
        ),
        "screening": {},
    }
    if summary is not None:
        result["screening"]["no_compression"] = summary["compression_count"] == 0
    if case["name"] in {"hang", "moving_anchor"}:
        tail = [row for row in samples if row["time_s"] > case["duration_s"] - 0.5]
        settled = force_summary([row["line_force_n"] for row in tail])
        result["settled_force"] = settled
        result["settled_mean_velocity_z_m_s"] = statistics.mean(
            row["velocity_world_m_s"][2] for row in tail
        )
        result["settled_max_speed_m_s"] = max(
            math.sqrt(sum(value * value for value in row["velocity_world_m_s"]))
            for row in tail
        )
        result["settled_mean_extension_m"] = statistics.mean(
            math.dist(row["position_world_m"], row["anchor_position_world_m"]) - 1
            for row in tail
        )
        result["settled_max_extension_m"] = max(
            math.dist(row["position_world_m"], row["anchor_position_world_m"]) - 1
            for row in tail
        )
        if case["name"] == "hang":
            result["screening"].update(
                force_within_one_percent=(
                    abs(settled["mean_n"] - 9.81) <= 0.0981 if settled else None
                ),
                speed_below_one_mm_s=result["settled_max_speed_m_s"] < 0.001,
                extension_below_one_mm=result["settled_max_extension_m"] < 0.001,
            )
        else:
            commanded_speed = case["inputs"]["anchor_velocity_z_m_s"]
            result["anchor_command_error_m"] = max(
                abs(
                    row["anchor_position_world_m"][2]
                    - commanded_speed * row.get("anchor_time_s", row["time_s"])
                )
                for row in samples
            )
            result["requested_anchor_endpoint_z_m"] = (
                commanded_speed * case["duration_s"]
            )
            result["realised_anchor_endpoint_z_m"] = samples[-1][
                "anchor_position_world_m"
            ][2]
            result["screening"]["anchor_tracks_command"] = (
                result["anchor_command_error_m"] < 1e-6
            )
    if case["name"] == "swing":
        period = estimate_period_s([row["time_s"] for row in samples], angles)
        reference = metadata.get("period_reference_s", 2 * math.pi / math.sqrt(9.81))
        result["period_s"] = period
        result["period_reference_s"] = reference
        result["period_relative_error"] = period / reference - 1 if period else None
        result["late_early_amplitude_ratio"] = max(
            abs(angle) for row, angle in zip(samples, angles) if row["time_s"] > 4
        ) / max(abs(angle) for row, angle in zip(samples, angles) if row["time_s"] < 2)
        result["screening"]["period_within_quarter_percent"] = (
            abs(period / reference - 1) < 0.0025 if period else False
        )
    if case["name"].startswith("slack_"):
        z0 = case["inputs"]["position_world_m"][2]
        v0 = case["inputs"]["velocity_world_m_s"][2]
        result["free_fall_position_error_m"] = max(
            abs(
                row["position_world_m"][2]
                - (
                    z0
                    + v0 * row["time_s"]
                    - 4.905 * row["time_s"] * (row["time_s"] + dt)
                )
            )
            for row in samples
        )
        result["free_fall_velocity_error_m_s"] = max(
            abs(row["velocity_world_m_s"][2] - (v0 - 9.81 * row["time_s"]))
            for row in samples
        )
        result["screening"].update(
            slack_force_zero=summary["minimum_n"] == summary["maximum_n"] == 0
            if summary
            else None,
            free_fall_position=result["free_fall_position_error_m"] < 1e-5,
            free_fall_velocity=result["free_fall_velocity_error_m_s"] < 1e-5,
        )
    return result


def _benchmark(factory: Any, device: str, steps: int) -> dict:
    import warp as wp

    candidate = factory(
        device=device,
        position_world_m=(math.sin(0.05), 0.0, -math.cos(0.05)),
        velocity_world_m_s=(0.0, 0.0, 0.0),
    )
    for _ in range(50):
        candidate.step(0.002)
        candidate.observe()
    result = {
        "worlds": 1,
        "cuda_graph": False,
        "steps_per_repeat": steps,
        "time_step_s": 0.002,
    }
    for with_observation in (False, True):
        timings = []
        for _ in range(3):
            wp.synchronize_device(device)
            start = time.perf_counter()
            for _ in range(steps):
                candidate.step(0.002)
                if with_observation:
                    candidate.observe()
            wp.synchronize_device(device)
            timings.append(time.perf_counter() - start)
            observation = candidate.observe()
            observation["time_s"] = candidate.time_s
            compare([observation], [observation])
        rate = steps / statistics.median(timings)
        result["step_and_observe" if with_observation else "step_only"] = {
            "wall_time_s": timings,
            "median_steps_per_s": rate,
            "simulated_s_per_wall_s": rate * 0.002,
        }
    return result


def main() -> int:
    """Run predeclared cases, retaining failed/unsupported outcomes separately."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", choices=("cpu", "cuda:0"), required=True)
    parser.add_argument(
        "--candidate", choices=("all", "tendon", "joint", "spring"), default="all"
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--benchmark-steps", type=int, default=500)
    args = parser.parse_args()
    if args.benchmark_steps <= 0:
        parser.error("--benchmark-steps must be positive")
    from .mujoco_candidates import JointPendulum, MujocoTendon
    from .spring_candidate import UnilateralSpring

    args.output_dir.mkdir(parents=True, exist_ok=False)
    factories = {
        "tendon": MujocoTendon,
        "joint": JointPendulum,
        "spring": UnilateralSpring,
    }
    import warp as wp

    device = wp.get_device(args.device)
    environment = {
        "utc": datetime.now(UTC).isoformat(),
        "platform": platform.platform(),
        "python": platform.python_version(),
        "device": str(device),
        "device_name": device.name,
        "cpu_model": next(
            (
                line.split(":", 1)[1].strip()
                for line in Path("/proc/cpuinfo").read_text().splitlines()
                if line.startswith("model name")
            ),
            None,
        ),
        "nvidia_inventory": subprocess.run(
            [
                "nvidia-smi",
                "--query-gpu=name,uuid,driver_version",
                "--format=csv,noheader",
            ],
            check=False,
            capture_output=True,
            text=True,
        ).stdout.strip()
        or None,
        "cuda_toolkit_version": wp.get_cuda_toolkit_version(),
        "cuda_driver_api_version": wp.get_cuda_driver_version(),
        "container_image": os.environ.get("BRICS_CONTAINER_IMAGE"),
        "packages": {
            name: importlib.metadata.version(name)
            for name in ("newton", "warp-lang", "mujoco", "mujoco-warp", "numpy")
        },
        "source_sha256": {
            path.name: hashlib.sha256(path.read_bytes()).hexdigest()
            for path in sorted(Path(__file__).parent.glob("*"))
            if path.is_file()
        },
    }
    write_json(args.output_dir / "environment.json", environment)
    report: dict[str, Any] = {"environment": environment, "cases": [], "benchmarks": {}}
    failures = 0
    for name, factory in factories.items():
        if args.candidate not in {"all", name}:
            continue
        cases = _cases()
        if name in {"spring", "tendon"}:
            sensitivity = (
                {"stiffness_n_m": 40000.0}
                if name == "spring"
                else {"limit_time_constant_s": 0.01}
            )
            cases.extend(
                [
                    {
                        **case,
                        "variant": "sensitivity",
                        "inputs": {**case["inputs"], **sensitivity},
                    }
                    for case in _cases()
                    if case["name"] in {"hang", "retension"}
                    and case["time_step_s"] == 0.001
                ]
            )
        for case in cases:
            identity = f"{name}-{case['name']}-{case['time_step_s']}-{case.get('variant', 'baseline')}"
            record: dict[str, Any] = {
                "candidate": name,
                "case": case,
                "identity": identity,
            }
            try:
                samples, metadata = _trajectory(factory, args.device, case)
                record.update(
                    outcome="completed",
                    metadata=metadata,
                    metrics=_metrics(samples, case, metadata),
                )
                checks = record["metrics"]["screening"].values()
                record["screening_passed"] = all(value is True for value in checks)
                write_json(
                    args.output_dir / f"{identity}.json", {**record, "samples": samples}
                )
                if (
                    case["name"] in {"swing", "retension"}
                    and case["time_step_s"] == 0.002
                ):
                    repeated, _ = _trajectory(factory, args.device, case)
                    record["replay"] = compare(samples, repeated)
                    write_json(
                        args.output_dir / f"{identity}-replay.json",
                        {"samples": repeated, "comparison": record["replay"]},
                    )
            except NotImplementedError as error:
                record.update(outcome="unsupported", reason=str(error))
            except Exception as error:  # noqa: BLE001 - retain failed experiments and exit 1
                failures += 1
                record.update(
                    outcome="failed",
                    reason=str(error),
                    traceback=traceback.format_exc(),
                )
            report["cases"].append(record)
            print(f"{identity}: {record['outcome']}", flush=True)
        try:
            report["benchmarks"][name] = _benchmark(
                factory, args.device, args.benchmark_steps
            )
        except Exception as error:  # noqa: BLE001 - retain failed experiments and exit 1
            failures += 1
            report["benchmarks"][name] = {
                "outcome": "failed",
                "reason": str(error),
                "traceback": traceback.format_exc(),
            }
    write_json(args.output_dir / "report.json", report)
    return int(failures > 0)


if __name__ == "__main__":
    raise SystemExit(main())
