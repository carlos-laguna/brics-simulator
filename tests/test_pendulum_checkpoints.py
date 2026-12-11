"""Actual-engine continuation references; exact numerical equality is the target."""

from dataclasses import replace
from itertools import pairwise
from typing import Any

import pytest

from brics.examples import pendulum
from brics.examples.pendulum import PendulumConfig, simulate_pendulum
from brics.pendulum_probe import compare_pendulum_trajectories


def test_controlled_steps_preserve_the_complete_reference(
    simulation_device: str,
) -> None:
    config = PendulumConfig(device=simulation_device, steps=40)
    reference = simulate_pendulum(config)
    scene = pendulum._PendulumScene(config)
    assert scene.sample == reference[0]
    prefix = scene.advance(19)
    assert prefix == reference[:20]
    assert scene.sample == scene.sample == reference[19]
    continuation = scene.advance(21)
    assert prefix[:-1] + continuation == reference
    assert scene.advance(0) == [reference[-1]]


def _diverge(scene: Any) -> None:
    # Diagnostic intervention only: excite real solver state with a lateral
    # initial velocity, then advance. No public actuator or altered solver.
    import newton

    velocity = scene.current.joint_qd.numpy()
    velocity[0] += 0.02
    scene.current.joint_qd.assign(velocity)
    newton.eval_fk(
        scene.model, scene.current.joint_q, scene.current.joint_qd, scene.current
    )
    scene.sample = scene._sample(0)
    scene.advance(min(37, scene.config.steps))


def _check_momentum(
    config: PendulumConfig, samples: list[pendulum.PendulumSample]
) -> None:
    impulse = [0.0] * 3
    for a, b in pairwise(samples):
        assert b.step_index == a.step_index + 1
        assert b.tension_time_s == a.time_s
        assert b.tension_n is not None
        for axis in range(3):
            change = (
                -a.position_world_m[axis] / a.line_length_m * b.tension_n
                + (config.mass_kg * config.gravity_z_m_s2 if axis == 2 else 0)
            ) * config.time_step_s
            impulse[axis] += change
            assert b.velocity_world_m_s[axis] - a.velocity_world_m_s[
                axis
            ] == pytest.approx(change / config.mass_kg, abs=2e-6, rel=0)
    for axis in range(3):
        assert config.mass_kg * (
            samples[-1].velocity_world_m_s[axis] - samples[0].velocity_world_m_s[axis]
        ) == pytest.approx(impulse[axis], abs=1e-5 * config.mass_kg, rel=0)


@pytest.mark.parametrize(
    "changes",
    [
        {},
        {"initial_extension_m": -0.01, "initial_radial_velocity_m_s": -0.08},
        {"initial_extension_m": -0.01, "initial_radial_velocity_m_s": 0.08},
        {"initial_extension_m": 0.0004, "initial_radial_velocity_m_s": -0.08},
        *[{"initial_extension_m": offset} for offset in (-1e-5, -5e-7, 0, 5e-7, 1e-5)],
    ],
    ids=[
        "swing",
        "slack-up",
        "slack-down",
        "unload",
        "below",
        "near-below",
        "nominal",
        "near-above",
        "above",
    ],
)
def test_replay_and_reused_checkpoints_preserve_entire_continuations(
    simulation_device: str,
    changes: dict[str, float],
) -> None:
    config = PendulumConfig(
        device=simulation_device,
        **({**changes, "time_step_s": 0.0005, "steps": 400} if changes else {}),
    )
    reference = simulate_pendulum(config)
    assert compare_pendulum_trajectories(reference, simulate_pendulum(config)).identical
    captures = {0, 1, config.steps // 2, config.steps - 1, config.steps}
    for a, b in pairwise(reference):
        if a.geometry_state != b.geometry_state or (
            a.loading_state is not None and a.loading_state != b.loading_state
        ):
            captures.update((a.step_index, b.step_index))
    source = pendulum._PendulumScene(config)
    snapshots = []
    observed = [source.sample]
    for step in sorted(captures):
        observed.extend(source.advance(step - source.sample.step_index)[1:])
        checkpoint = source.capture()
        assert checkpoint.sample == checkpoint.sample == reference[step]
        assert source.capture().sample == checkpoint.sample
        snapshots.append(checkpoint)
    assert observed == reference  # Capture and repeated reads did not change dynamics.
    for checkpoint in snapshots:
        step = checkpoint.sample.step_index
        fresh = pendulum._PendulumScene(config)
        # Re-establish a divergent engine history at every capture; a destination
        # that already continued a restored snapshot is an ordinary advanced run.
        divergent = pendulum._PendulumScene(config)
        _diverge(divergent)
        assert divergent.sample != reference[divergent.sample.step_index]
        for destination in (fresh, divergent, fresh):
            destination.restore(checkpoint)
            assert destination.sample == reference[step]
            continuation = destination.advance(config.steps - step)
            comparison = compare_pendulum_trajectories(reference[step:], continuation)
            assert comparison.identical, comparison
            assert destination.previous_native_time == source.previous_native_time
            _check_momentum(config, continuation)
        # Earlier destinations and the completed source cannot mutate this snapshot.
        assert checkpoint.sample == reference[step]
    print(
        f"{simulation_device}: captures={sorted(captures)}, config={config}, exact replay/restore"
    )


def test_public_checkpoint_continuation_keeps_original_budget(
    simulation_device: str,
) -> None:
    config = PendulumConfig(device=simulation_device, steps=40)
    checkpoint = pendulum.capture_pendulum(config, 1)
    expected = simulate_pendulum(config)[1:]
    assert pendulum.continue_pendulum(checkpoint) == expected
    assert pendulum.continue_pendulum(checkpoint, steps=0) == expected[:1]
    with pytest.raises(ValueError, match="budget"):
        pendulum.continue_pendulum(checkpoint, steps=40)


@pytest.mark.parametrize(
    "fault", ["config", "representation", "incomplete", "nonfinite", "sample"]
)
def test_invalid_restore_leaves_destination_usable(
    simulation_device: str,
    fault: str,
) -> None:
    config = PendulumConfig(device=simulation_device, steps=40)
    source = pendulum._PendulumScene(config)
    source.advance(10)
    checkpoint = source.capture()
    if fault == "config":
        other = pendulum._PendulumScene(replace(config, mass_kg=2))
        checkpoint = other.capture()
    else:
        state = checkpoint._state
        if fault == "representation":
            state = replace(state, revision=999)
        elif fault == "incomplete":
            state = replace(state, native=())
        elif fault == "nonfinite":
            state = replace(state, native=(float("nan"), *state.native[1:]))
        else:
            state = replace(state, sample=replace(state.sample, tension_time_s=0))
        checkpoint = replace(checkpoint, _state=state)
    destination = pendulum._PendulumScene(config)
    destination.advance(3)
    with pytest.raises(ValueError, match="checkpoint|Checkpoint"):
        destination.restore(checkpoint)
    assert destination.advance(37) == simulate_pendulum(config)[3:]


def test_step_zero_capture_preserves_unavailable_force(simulation_device: str) -> None:
    config = PendulumConfig(device=simulation_device, steps=2)
    checkpoint = pendulum.capture_pendulum(config, 0)
    assert checkpoint.sample.tension_n is None
    assert checkpoint.sample.tension_time_s is None
    assert checkpoint.sample.loading_state is None
    assert pendulum.continue_pendulum(checkpoint) == simulate_pendulum(config)


def test_restoration_replaces_stale_controls_and_rebuilds_native_work(
    simulation_device: str,
) -> None:
    config = PendulumConfig(device=simulation_device, steps=40)
    source = pendulum._PendulumScene(config)
    source.advance(1)
    checkpoint = source.capture()
    expected = source.advance(39)
    destination = pendulum._PendulumScene(config)
    _diverge(destination)
    destination.control.joint_f.fill_(0.1)
    destination.current.body_f.fill_(0.1)
    destination.following.joint_q.fill_(0.5)
    if simulation_device == "cpu":
        destination.solver.mj_data.qacc[:] = 100
        destination.solver.mj_data.efc_force[:] = 100
    else:
        destination.solver.mjw_data.qacc.fill_(100)
        destination.solver.mjw_data.efc.force.fill_(100)
    destination.restore(checkpoint)
    assert destination.sample == checkpoint.sample
    assert destination.advance(39) == expected


def test_missing_warm_start_changes_real_continuation(simulation_device: str) -> None:
    config = PendulumConfig(device=simulation_device, steps=40)
    checkpoint = pendulum.capture_pendulum(config, 1)
    reference = pendulum.continue_pendulum(checkpoint)
    destination = pendulum._PendulumScene(config)
    destination.restore(checkpoint)
    if simulation_device == "cpu":
        destination.solver.mj_data.qacc_warmstart[:] = 100
    else:
        destination.solver.mjw_data.qacc_warmstart.fill_(100)
    assert not compare_pendulum_trajectories(
        reference, destination.advance(39)
    ).identical


def test_changed_native_model_is_incompatible_without_poisoning_destination(
    simulation_device: str,
) -> None:
    config = PendulumConfig(device=simulation_device, steps=4)
    checkpoint = pendulum.capture_pendulum(config, 1)
    destination = pendulum._PendulumScene(config)
    destination.solver.mj_model.opt.iterations = 99
    with pytest.raises(ValueError, match="Incompatible"):
        destination.restore(checkpoint)
    destination.solver.mj_model.opt.iterations = 100
    assert destination.advance(4) == simulate_pendulum(config)


def test_checkpoint_refuses_persistence(simulation_device: str) -> None:
    import pickle

    checkpoint = pendulum.capture_pendulum(
        PendulumConfig(device=simulation_device, steps=0), 0
    )
    with pytest.raises(TypeError, match="in-memory"):
        pickle.dumps(checkpoint)


def test_native_restore_failure_preserves_error_and_invalidates_destination(
    simulation_device: str,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import mujoco
    import mujoco_warp

    config = PendulumConfig(device=simulation_device, steps=4)
    checkpoint = pendulum.capture_pendulum(config, 1)
    destination = pendulum._PendulumScene(config)
    module, name = (
        (mujoco, "mj_setState")
        if simulation_device == "cpu"
        else (mujoco_warp, "set_state")
    )
    original = getattr(module, name)
    failure = RuntimeError("native write failed")

    def fail(*args: Any, **kwargs: Any) -> None:
        original(*args, **kwargs)
        raise failure

    with monkeypatch.context() as patch:
        patch.setattr(module, name, fail)
        with pytest.raises(RuntimeError) as caught:
            destination.restore(checkpoint)
    assert caught.value is failure
    with pytest.raises(pendulum.SimulationError, match="unusable"):
        destination.advance(1)
    assert pendulum.continue_pendulum(checkpoint) == simulate_pendulum(config)[1:]


def test_non_finite_hidden_native_state_fails_capture(simulation_device: str) -> None:
    scene = pendulum._PendulumScene(PendulumConfig(device=simulation_device, steps=4))
    scene.advance(1)
    if simulation_device == "cpu":
        scene.solver.mj_data.qacc_warmstart[:] = float("nan")
    else:
        scene.solver.mjw_data.qacc_warmstart.fill_(float("nan"))
    with pytest.raises(pendulum.SimulationError, match="Non-finite.*checkpoint"):
        scene.capture()


@pytest.mark.parametrize(
    "changes",
    [
        {
            "mass_kg": 0.5,
            "initial_angle_rad": -0.05,
            "initial_extension_m": -0.01,
            "initial_radial_velocity_m_s": -0.08,
        },
        {
            "mass_kg": 2.0,
            "initial_angle_rad": 0.05,
            "initial_extension_m": 0.0004,
            "initial_radial_velocity_m_s": -0.08,
        },
    ],
)
def test_fine_step_mass_and_angle_corners_preserve_transition_continuation(
    simulation_device: str,
    changes: dict[str, float],
) -> None:
    config = PendulumConfig(
        device=simulation_device, time_step_s=0.00025, steps=800, **changes
    )
    reference = simulate_pendulum(config)
    checkpoint = pendulum.capture_pendulum(config, 1)
    restored = pendulum.continue_pendulum(checkpoint)
    assert restored == reference[1:]
    _check_momentum(config, restored)
