"""Unsupported diagnostic of projected versus native tendon constraint force.

Run with ``python -m experiments.suspension_solver.force_diagnostic --output PATH``
inside the pinned Isaac container. This intentionally preserves the frozen PR 0
candidate and its recorded force channel while inspecting native constraint rows.
"""

import argparse
import hashlib
import importlib.metadata
import math
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from .analysis import write_json


def tendon_limit_force_n(
    constraint_types: Sequence[int],
    constraint_ids: Sequence[int],
    forces_n: Sequence[float],
    *,
    active_count: int,
    tendon_id: int,
    limit_type: int,
) -> float:
    """Sum active limit rows for a verified native tendon, without clamping.

    Args:
        constraint_types: Native row type codes, including allocated inactive rows.
        constraint_ids: Native entity IDs aligned with the constraint rows.
        forces_n: Native constraint multipliers in newtons, aligned with rows.
        active_count: Number of active rows, bounded by all three array lengths.
        tendon_id: ID already resolved and verified against the native model.
        limit_type: Native enum value identifying a tendon limit constraint.

    Returns:
        Sum of matching multipliers; zero when this verified channel has no
        active row. Negative values remain negative for diagnosis. For this
        experiment only the upper limit can engage, so positive means tension.

    Raises:
        ValueError: If active rows exceed allocation or a selected force is non-finite.
    """
    if (
        not 0
        <= active_count
        <= min(len(constraint_types), len(constraint_ids), len(forces_n))
    ):
        raise ValueError("active_count exceeds available constraint rows")
    selected = [
        float(forces_n[index])
        for index in range(active_count)
        if constraint_types[index] == limit_type and constraint_ids[index] == tendon_id
    ]
    if not all(map(math.isfinite, selected)):
        raise ValueError("Selected native force must be finite")
    return sum(selected)


def _run_device(device: str) -> dict[str, Any]:
    import mujoco

    from .mujoco_candidates import MujocoTendon

    scene = MujocoTendon(
        device=device,
        position_world_m=(0.0, 0.0, -1.0),
        velocity_world_m_s=(0.0, 0.0, 0.0),
        anchor_velocity_z_m_s=-0.05,
    )
    native_model = scene.solver.mj_model
    tendon_id = int(native_model.tendon("line").id)
    if not native_model.tendon_limited[tendon_id] or list(
        native_model.tendon_range[tendon_id]
    ) != [0.0, 1.0]:
        raise RuntimeError("Expected named upper-limit tendon with range [0, 1] m")
    limit_type = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON)
    samples = []
    for index in range(1000):
        scene.step(0.002)
        observation = scene.observe()
        if device == "cpu":
            data = scene.solver.mj_data
            count = int(data.nefc)
            types, ids, forces = data.efc_type, data.efc_id, data.efc_force
        else:
            data = scene.solver.mjw_data
            count = int(data.nefc.numpy()[0])
            types = data.efc.type.numpy()[0]
            ids = data.efc.id.numpy()[0]
            forces = data.efc.force.numpy()[0]
        native_force = tendon_limit_force_n(
            types,
            ids,
            forces,
            active_count=count,
            tendon_id=tendon_id,
            limit_type=limit_type,
        )
        samples.append(
            {
                "step_index": index + 1,
                "time_s": (index + 1) * 0.002,
                "force_time_s": index * 0.002,
                "qfrc_projection_n": observation["line_force_n"],
                "native_limit_force_n": native_force,
                "active_rows": [
                    {
                        "type": int(types[i]),
                        "id": int(ids[i]),
                        "force_n": float(forces[i]),
                    }
                    for i in range(count)
                ],
            }
        )
    negative = [row for row in samples if row["qfrc_projection_n"] < 0.0]
    tail = samples[-250:]
    return {
        "metadata": scene.metadata(),
        "tendon_name": "line",
        "tendon_id": tendon_id,
        "limit_type": limit_type,
        "negative_projection_count": len(negative),
        "minimum_projection_n": min(row["qfrc_projection_n"] for row in samples),
        "negative_native_count": sum(
            row["native_limit_force_n"] < 0.0 for row in samples
        ),
        "minimum_native_limit_n": min(row["native_limit_force_n"] for row in samples),
        "max_abs_difference_n": max(
            abs(row["qfrc_projection_n"] - row["native_limit_force_n"])
            for row in samples
        ),
        "negative_projection_all_native_zero": all(
            row["native_limit_force_n"] == 0.0 for row in negative
        ),
        "tail_zero_force_fraction": sum(
            row["native_limit_force_n"] == 0.0 for row in tail
        )
        / len(tail),
        "tail_maximum_native_force_n": max(row["native_limit_force_n"] for row in tail),
        "samples": samples,
    }


def main() -> None:
    """Run both native execution paths and write a new, finite JSON artifact."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    source_names = ("force_diagnostic.py", "mujoco_candidates.py", "analysis.py")
    record = {
        "description": "Native tendon multiplier versus frozen PR 0 force projection",
        "time_step_s": 0.002,
        "steps": 1000,
        "tail_duration_s": 0.5,
        "versions": {
            name: importlib.metadata.version(name)
            for name in ("newton", "warp-lang", "mujoco", "mujoco-warp")
        },
        "source_sha256": {
            name: hashlib.sha256(
                Path(__file__).with_name(name).read_bytes()
            ).hexdigest()
            for name in source_names
        },
        "devices": {device: _run_device(device) for device in ("cpu", "cuda:0")},
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_json(args.output, record)
    print(f"Saved force diagnostic to {args.output}")


if __name__ == "__main__":
    main()
