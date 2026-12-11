"""Exact full commanded continuation, never hidden-state copying as acceptance."""

from dataclasses import replace
from itertools import pairwise
from typing import Any

import pytest

from brics.examples import actuation
from brics.examples.actuation import ActuationConfig, VelocityCommand
from tests.test_actuation_reference import check_momentum, motion_config


def _diverge(scene: Any) -> None:
    # Test-only real command history under the same model/settings. This private
    # intervention is not a supported alternate-future schedule API.
    original = scene.config
    scene.config = replace(
        original, commands=(VelocityCommand(0, 0.05), VelocityCommand(50, -0.05))
    )
    scene.advance(100)
    scene.config = original


@pytest.mark.parametrize(
    "case", ["motion", "lower-limit", "upper-limit", "saturation", "swing"]
)
def test_replay_capture_and_fresh_divergent_reused_continuation_are_exact(
    simulation_device: str, case: str
) -> None:
    config = motion_config(simulation_device)
    if case in ("lower-limit", "upper-limit"):
        sign = -1 if case == "lower-limit" else 1
        config = replace(
            config,
            steps=2000,
            commands=(
                VelocityCommand(0, sign * 0.08),
                VelocityCommand(1500, -sign * 0.05),
                VelocityCommand(1875, 0),
            ),
        )
    if case == "saturation":
        config = replace(config, effort_limit_n=22)
    if case == "swing":
        config = replace(config, initial_angle_rad=0.05)
    reference = actuation.simulate_actuation(config)
    assert actuation.simulate_actuation(config) == reference
    captures = {0, 1, config.steps // 2, config.steps - 1, config.steps}
    for command in config.commands:
        captures.update(
            (max(0, command.step_index - 1), command.step_index, command.step_index + 1)
        )
    for a, b in pairwise(reference):
        if a.joint_limit_state is not None and (
            a.joint_limit_state != b.joint_limit_state
            or a.effort_saturated != b.effort_saturated
        ):
            captures.update((a.step_index, b.step_index))
    source = actuation._ActuationScene(config)
    snapshots = []
    observed = [source.sample]
    for k in sorted(captures):
        observed.extend(source.advance(k - source.sample.step_index)[1:])
        checkpoint = source.capture()
        assert (
            source.capture().sample
            == checkpoint.sample
            == source.sample
            == reference[k]
        )
        snapshots.append(checkpoint)
    assert observed == reference
    for checkpoint in snapshots:
        k = checkpoint.sample.step_index
        fresh = actuation._ActuationScene(config)
        divergent = actuation._ActuationScene(config)
        _diverge(divergent)
        assert divergent.sample != reference[100]
        for destination in (fresh, divergent, fresh):
            destination.restore(checkpoint)
            continuation = destination.advance(config.steps - k)
            assert continuation == reference[k:], (case, k)
            assert destination.previous_native_time == source.previous_native_time
            check_momentum(config, continuation)
        assert checkpoint.sample == reference[k]
    print(
        f"{simulation_device}: {case}, captures={sorted(captures)}, exact replay and fresh/divergent/reused restore"
    )


def test_public_continuation_keeps_original_schedule_clock_and_budget(
    simulation_device: str,
) -> None:
    config = ActuationConfig(
        device=simulation_device,
        steps=80,
        commands=(VelocityCommand(1, -0.05), VelocityCommand(50, 0.05)),
    )
    checkpoint = actuation.capture_actuation(config, 49)
    assert (
        actuation.continue_actuation(checkpoint)
        == actuation.simulate_actuation(config)[49:]
    )
    assert actuation.continue_actuation(checkpoint, steps=0) == [checkpoint.sample]
    with pytest.raises(ValueError, match="budget"):
        actuation.continue_actuation(checkpoint, steps=32)


@pytest.mark.parametrize(
    "fault", ["schedule", "effort", "incomplete", "nonfinite", "sample", "revision"]
)
def test_rejected_snapshot_leaves_destination_usable(
    simulation_device: str, fault: str
) -> None:
    config = ActuationConfig(
        device=simulation_device, steps=80, commands=(VelocityCommand(0, -0.05),)
    )
    source = actuation._ActuationScene(config)
    source.advance(10)
    checkpoint = source.capture()
    if fault == "schedule":
        checkpoint = actuation.capture_actuation(
            replace(config, commands=(VelocityCommand(0, 0.05),)), 10
        )
    elif fault == "effort":
        checkpoint = actuation.capture_actuation(replace(config, effort_limit_n=22), 10)
    else:
        state = checkpoint._state
        if fault == "incomplete":
            state = replace(state, controls=())
        elif fault == "nonfinite":
            state = replace(state, native=(float("nan"), *state.native[1:]))
        elif fault == "sample":
            state = replace(state, sample=replace(state.sample, native_input_m_s=0))
        else:
            state = replace(state, revision=999)
        checkpoint = replace(checkpoint, _state=state)
    destination = actuation._ActuationScene(config)
    destination.advance(3)
    with pytest.raises(ValueError, match="checkpoint|Checkpoint"):
        destination.restore(checkpoint)
    assert destination.advance(77) == actuation.simulate_actuation(config)[3:]


@pytest.mark.parametrize("fault", ["cursor", "held-command", "warmstart"])
def test_omitted_state_is_detected_in_actual_future_motion(
    simulation_device: str, fault: str
) -> None:
    config = ActuationConfig(
        device=simulation_device,
        steps=100,
        commands=(VelocityCommand(0, -0.05), VelocityCommand(50, 0.05)),
    )
    checkpoint = actuation.capture_actuation(config, 49)
    reference = actuation.continue_actuation(checkpoint)
    destination = actuation._ActuationScene(config)
    destination.restore(checkpoint)
    if fault == "cursor":
        destination.schedule_index = 1
    elif fault == "held-command":
        destination.requested_velocity = 0.05
    elif simulation_device == "cpu":
        destination.solver.mj_data.qacc_warmstart[:] = 100
    else:
        destination.solver.mjw_data.qacc_warmstart.fill_(100)
    actual = destination.advance(51)
    assert actual != reference
    if fault == "warmstart":
        # CPU native force changes can survive even when Newton's float32 body
        # state rounds identically. Force is part of exact continuation too.
        assert any(
            a.tension_n != b.tension_n for a, b in zip(actual, reference, strict=True)
        )
    else:
        assert any(
            a.position_world_m != b.position_world_m
            or a.joint_velocity_m_s != b.joint_velocity_m_s
            for a, b in zip(actual, reference, strict=True)
        )
