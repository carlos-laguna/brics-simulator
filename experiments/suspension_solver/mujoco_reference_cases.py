"""Explicitly invoked smoke references for exploratory solver constructions."""

from math import isclose

import pytest

from experiments.suspension_solver.mujoco_candidates import JointPendulum, MujocoTendon


@pytest.mark.parametrize("candidate", [JointPendulum, MujocoTendon])
@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_vertical_hang_supports_weight(candidate: type, device: str) -> None:
    scene = candidate(
        device=device,
        position_world_m=(0.0, 0.0, -1.0),
        velocity_world_m_s=(0.0, 0.0, 0.0),
    )
    assert scene.observe()["line_force_n"] is None
    for _ in range(400):
        scene.step(0.005)
    sample = scene.observe()
    assert abs(sample["position_world_m"][2] + 1.0) < 0.005
    assert isclose(sample["line_force_n"], 9.81, rel_tol=0.01)


def test_joint_rejects_slack_initial_state() -> None:
    with pytest.raises(NotImplementedError, match="fixed-length"):
        JointPendulum(
            device="cpu",
            position_world_m=(0.0, 0.0, -0.8),
            velocity_world_m_s=(0.0, 0.0, 0.0),
        )


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_tendon_slack_falls_without_line_force(device: str) -> None:
    scene = MujocoTendon(
        device=device,
        position_world_m=(0.0, 0.0, -0.8),
        velocity_world_m_s=(0.0, 0.0, 0.0),
    )
    for _ in range(10):
        scene.step(0.005)
    sample = scene.observe()
    assert abs(sample["line_force_n"]) < 1.0e-6
    assert isclose(sample["velocity_world_m_s"][2], -9.81 * 0.05, abs_tol=2e-6)


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_tendon_records_actual_prescribed_anchor_pose(device: str) -> None:
    scene = MujocoTendon(
        device=device,
        position_world_m=(0.0, 0.0, -1.0),
        velocity_world_m_s=(0.0, 0.0, 0.0),
        anchor_velocity_z_m_s=-0.05,
    )
    for _ in range(50):
        scene.step(0.002)
    # The pose is applied at interval start, so the stored anchor pose belongs
    # to t=0.098 s even though the dynamic payload has advanced to t=0.1 s.
    assert isclose(
        scene.observe()["anchor_position_world_m"][2],
        -0.05 * 49 * 0.002,
        abs_tol=1.0e-7,
    )
