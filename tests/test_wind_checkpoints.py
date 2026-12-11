"""Full native disturbed continuation, including real divergent force histories."""

from dataclasses import replace
from itertools import pairwise
from typing import Any

import pytest

from brics.examples import wind
from brics.examples.actuation import ActuationConfig, VelocityCommand
from brics.examples.wind import RectangularGust, WindConfig, capture_wind, continue_wind
from tests.test_wind_reference import check_wind_momentum, motion_config


@pytest.mark.parametrize("case", ["constant", "gust-motion", "opposing", "limit"])
def test_exact_replay_and_full_fresh_force_command_divergent_reused_continuation(
    simulation_device: str, case: str
) -> None:
    config = motion_config(simulation_device)
    if case == "constant":
        config = WindConfig(ActuationConfig(device=simulation_device, steps=1000), 0.2)
    elif case == "gust-motion":
        config = replace(
            config,
            actuation=replace(
                config.actuation, initial_angle_rad=0.01, effort_limit_n=22
            ),
        )
    elif case == "opposing":
        config = replace(
            config,
            baseline_force_x_world_n=0.2,
            gust=RectangularGust(500, 500, -0.2),
            actuation=replace(config.actuation, initial_angle_rad=-0.01),
        )
    else:
        config = WindConfig(
            ActuationConfig(
                device=simulation_device,
                steps=2000,
                initial_angle_rad=-0.01,
                commands=(
                    VelocityCommand(0, -0.08),
                    VelocityCommand(1500, 0.05),
                    VelocityCommand(1875, 0),
                ),
            ),
            -0.1,
            RectangularGust(1000, 500, -0.1),
        )
    steps = config.actuation.steps
    reference = wind.simulate_wind(config)
    assert wind.simulate_wind(config) == reference
    captures = {0, 1, steps // 2, steps - 1, steps}
    events = [c.step_index for c in config.actuation.commands]
    if config.gust:
        events += [
            config.gust.start_step,
            config.gust.start_step + config.gust.duration_steps,
        ]
    for k in events:
        captures.update(i for i in (k - 1, k, k + 1) if 0 <= i <= steps)
    for a, b in pairwise(reference):
        if a.actuation.joint_limit_state is not None and (
            a.actuation.joint_limit_state != b.actuation.joint_limit_state
            or a.actuation.effort_saturated != b.actuation.effort_saturated
        ):
            captures.update((a.actuation.step_index, b.actuation.step_index))
    source = wind._WindScene(config)
    snapshots = []
    observed = [source.wind_sample]
    for k in sorted(captures):
        observed.extend(source.advance_wind(k - source.sample.step_index)[1:])
        snapshot = source.capture_wind()
        assert (
            source.capture_wind().sample
            == snapshot.sample
            == source.wind_sample
            == reference[k]
        )
        snapshots.append(snapshot)
    assert observed == reference
    for snapshot in snapshots:
        k = snapshot.sample.actuation.step_index
        fresh = wind._WindScene(config)
        divergent = wind._WindScene(config)
        # Every capture gets a newly engine-driven history with opposite wind.
        # This stays private: compatibility still binds original wind/commands.
        history_force = (
            -0.2
            if reference[k].native_wind_force_world_n
            and reference[k].native_wind_force_world_n[0] > 0
            else 0.2
        )
        divergent.wind_config = replace(
            config, baseline_force_x_world_n=history_force, gust=None
        )
        divergent.config = replace(
            config.actuation,
            commands=(VelocityCommand(0, 0.05), VelocityCommand(50, -0.05)),
        )
        divergent.advance_wind(100)
        assert (
            divergent.wind_sample.actuation.position_world_m
            != reference[100].actuation.position_world_m
        )
        assert (
            divergent.wind_sample.native_wind_force_world_n
            != reference[k].native_wind_force_world_n
        )
        divergent.wind_config = config
        divergent.config = config.actuation
        for target in (fresh, divergent, fresh):
            target.restore_wind(snapshot)
            assert target.wind_sample == reference[k]
            suffix = target.advance_wind(steps - k)
            assert suffix == reference[k:], (case, k)
            assert target.previous_native_time == source.previous_native_time
            check_wind_momentum(config, suffix)
        assert snapshot.sample == reference[k]
    print(
        f"{simulation_device}: {case} captures={sorted(captures)} exact replay/fresh/divergent/reused continuation"
    )


def test_public_snapshot_keeps_original_profiles_budget_and_cached_boundary(
    simulation_device: str,
) -> None:
    config = WindConfig(
        ActuationConfig(
            device=simulation_device,
            steps=40,
            commands=(VelocityCommand(7, -0.05), VelocityCommand(30, 0.05)),
        ),
        0,
        RectangularGust(7, 13, 0.2),
    )
    reference = wind.simulate_wind(config)
    for k in (0, 7, 8, 19, 20, 21, 39, 40):
        checkpoint = capture_wind(config, k)
        assert checkpoint.config == config
        assert continue_wind(checkpoint) == reference[k:]
        assert continue_wind(checkpoint, steps=0) == [checkpoint.sample]
        with pytest.raises(ValueError, match="budget"):
            continue_wind(checkpoint, steps=41 - k)


@pytest.mark.parametrize(
    "fault",
    [
        "wind-profile",
        "command-profile",
        "corrupt-cache",
        "revision",
        "nonfinite-native",
        "incomplete-native",
        "missing-servo",
    ],
)
def test_incompatible_or_incomplete_snapshot_rejects_before_mutation(
    simulation_device: str, fault: str
) -> None:
    config = WindConfig(
        ActuationConfig(device=simulation_device, steps=40),
        0.1,
        RectangularGust(7, 13, 0.1),
    )
    checkpoint = capture_wind(config, 10)
    if fault == "wind-profile":
        checkpoint = capture_wind(replace(config, gust=RectangularGust(8, 13, 0.1)), 10)
    elif fault == "command-profile":
        checkpoint = capture_wind(
            replace(
                config,
                actuation=replace(
                    config.actuation, commands=(VelocityCommand(1, 0.05),)
                ),
            ),
            10,
        )
    elif fault == "corrupt-cache":
        checkpoint = replace(
            checkpoint,
            _sample=replace(checkpoint.sample, native_wind_force_world_n=(0, 0, 0)),
        )
    elif fault == "revision":
        checkpoint = replace(checkpoint, _revision=999)
    elif fault == "missing-servo":
        checkpoint = replace(checkpoint, _servo=None)
    else:
        servo = checkpoint._servo
        state = replace(
            servo._state,
            native=()
            if fault == "incomplete-native"
            else (float("nan"), *servo._state.native[1:]),
        )
        checkpoint = replace(checkpoint, _servo=replace(servo, _state=state))
    target = wind._WindScene(config)
    target.advance_wind(3)
    with pytest.raises(ValueError, match="checkpoint|Checkpoint"):
        target.restore_wind(checkpoint)
    assert target.advance_wind(37) == wind.simulate_wind(config)[3:]


@pytest.mark.parametrize(
    "fault",
    ["wind-boundary", "held-command", "warmstart", "native-force", "body-buffers"],
)
def test_state_dependencies_are_decided_by_future_engine_observations(
    simulation_device: str, fault: str
) -> None:
    import warp as wp

    config = WindConfig(
        ActuationConfig(
            device=simulation_device,
            steps=80,
            commands=(VelocityCommand(0, -0.05), VelocityCommand(50, 0.05)),
        ),
        0,
        RectangularGust(7, 43, 0.2),
    )
    checkpoint = capture_wind(config, 49)
    expected = continue_wind(checkpoint)
    target = wind._WindScene(config)
    target.restore_wind(checkpoint)
    if fault == "wind-boundary":
        target.wind_config = replace(config, gust=RectangularGust(7, 44, 0.2))
    elif fault == "held-command":
        target.requested_velocity = 0.05
    elif fault == "warmstart":
        if simulation_device == "cpu":
            target.solver.mj_data.qacc_warmstart[:] = 100
        else:
            target.solver.mjw_data.qacc_warmstart.fill_(100)
    elif fault == "native-force":
        if simulation_device == "cpu":
            target.solver.mj_data.xfrc_applied[:] = 9
            target.solver.mj_data.qfrc_applied[:] = 9
        else:
            target.solver.mjw_data.xfrc_applied.fill_(
                wp.spatial_vector(9, 9, 9, 9, 9, 9)
            )
            target.solver.mjw_data.qfrc_applied.fill_(9)
    else:
        for state in (target.current, target.following):
            state.body_f.fill_(wp.spatial_vector(9, 9, 9, 9, 9, 9))
    actual = target.advance_wind(31)
    if fault in ("native-force", "body-buffers"):
        assert actual == expected  # Overwritten before next use, not hidden dependence.
    else:
        assert actual != expected
        assert any(
            a.actuation.tension_n != b.actuation.tension_n
            or a.native_wind_force_world_n != b.native_wind_force_world_n
            for a, b in zip(actual, expected, strict=True)
        )


def test_native_restore_failure_poisons_only_destination_and_snapshot_cannot_persist(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    import pickle

    import mujoco
    import mujoco_warp

    from brics.examples.free_fall import SimulationError

    config = WindConfig(ActuationConfig(device=simulation_device, steps=20), 0.2)
    snapshot = capture_wind(config, 10)
    with pytest.raises(TypeError, match="in-memory"):
        pickle.dumps(snapshot)
    target = wind._WindScene(config)
    error = RuntimeError("native write failed")

    def fail(*args: Any, **kwargs: Any) -> None:
        raise error

    with monkeypatch.context() as patch:
        patch.setattr(
            mujoco if simulation_device == "cpu" else mujoco_warp,
            "mj_setState" if simulation_device == "cpu" else "set_state",
            fail,
        )
        with pytest.raises(RuntimeError) as caught:
            target.restore_wind(snapshot)
        assert caught.value is error
    with pytest.raises(SimulationError, match="unusable"):
        target.advance_wind(1)
    assert continue_wind(snapshot) == wind.simulate_wind(config)[10:]


@pytest.mark.parametrize("history", ["force-only", "command-only"])
def test_separate_divergent_histories_restore_across_zero_and_nonzero_future(
    simulation_device: str, history: str
) -> None:
    config = WindConfig(
        ActuationConfig(
            device=simulation_device,
            steps=1300,
            commands=(
                VelocityCommand(0, -0.05),
                VelocityCommand(750, 0),
                VelocityCommand(1000, 0.05),
                VelocityCommand(1250, 0),
            ),
        ),
        0,
        RectangularGust(250, 250, 0.2),
    )
    reference = wind.simulate_wind(config)
    for k in (249, 250, 499, 500, 501):
        snapshot = capture_wind(config, k)
        target = wind._WindScene(config)
        if history == "force-only":
            target.wind_config = replace(
                config, baseline_force_x_world_n=-0.2, gust=None
            )
        else:
            target.config = replace(
                config.actuation, commands=(VelocityCommand(0, 0.05),)
            )
        target.advance_wind(100)
        assert (
            target.sample.position_world_m != reference[100].actuation.position_world_m
        )
        target.wind_config, target.config = config, config.actuation
        target.restore_wind(snapshot)
        actual = target.advance_wind(config.actuation.steps - k)
        assert actual == reference[k:]
        check_wind_momentum(config, actual)


def test_nonfinite_native_force_or_cached_point_cannot_be_captured(
    simulation_device: str,
) -> None:
    from brics.examples.free_fall import SimulationError

    config = WindConfig(ActuationConfig(device=simulation_device, steps=40), 0.2)
    target = wind._WindScene(config)
    target.advance_wind(10)
    saved = target.wind_sample
    target.wind_sample = replace(
        saved, native_application_point_world_m=(float("nan"), 0, 0)
    )
    with pytest.raises(SimulationError, match="Non-finite"):
        target.capture_wind()
    target.wind_sample = saved
    if simulation_device == "cpu":
        target.solver.mj_data.xfrc_applied[:] = float("nan")
    else:
        import warp as wp

        target.solver.mjw_data.xfrc_applied.fill_(
            wp.spatial_vector(*([float("nan")] * 6))
        )
    with pytest.raises(SimulationError, match="Non-finite"):
        target.capture_wind()
