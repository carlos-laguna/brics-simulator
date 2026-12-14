"""Real native continuation of physics and prefix-derived evaluator history."""

import pickle
from dataclasses import replace
from itertools import pairwise

import pytest

from brics.examples.actuation import VelocityCommand
from brics.examples.safety import (
    _SafetyScene,
    capture_safety,
    continue_safety,
    safety_reference,
    simulate_safety,
)
from brics.safety import BoxGeometry, ExclusionZone
from brics.safety_probe import SafetyProbeConfig, run_safety_probe
from tests.test_contact_reference import check_contact_momentum


@pytest.mark.parametrize("reference", ["seat", "rim", "zone", "overspeed", "release"])
def test_exact_safety_replay_full_fresh_divergent_and_reused_continuation(
    simulation_device: str, reference: str
) -> None:
    config = safety_reference(reference, device=simulation_device)
    expected = simulate_safety(config)
    assert simulate_safety(config) == expected
    count = config.contact.wind.actuation.steps
    captures = {0, 1, count // 2, count - 1, count}
    for left, right in pairwise(expected):
        if (
            left.phase != right.phase
            or tuple(m.violating for m in left.margins)
            != tuple(m.violating for m in right.margins)
            or len(left.contact.contacts or ()) != len(right.contact.contacts or ())
        ):
            captures.update(
                (
                    left.contact.wind.actuation.step_index,
                    right.contact.wind.actuation.step_index,
                )
            )
    for command in config.contact.wind.actuation.commands:
        captures.update((command.step_index, min(count, command.step_index + 1)))
    if config.contact.wind.gust:
        gust = config.contact.wind.gust
        for k in (gust.start_step, gust.start_step + gust.duration_steps):
            captures.update((k, min(count, k + 1)))
    source = _SafetyScene(config)
    snapshots = []
    for k in sorted(captures):
        source.advance_safety(k - source.sample.step_index)
        snapshot = source.capture_safety()
        assert source.capture_safety().sample == snapshot.sample == expected[k]
        snapshots.append(snapshot)
    assert source.history == expected
    for snapshot in snapshots:
        k = snapshot.sample.contact.wind.actuation.step_index
        fresh, divergent = _SafetyScene(config), _SafetyScene(config)
        history_steps = min(
            count,
            round(
                (0.8 if reference == "rim" else 1.5)
                / config.contact.wind.actuation.time_step_s
            ),
        )
        active = bool(snapshot.sample.contact.contacts)
        commands = () if active or reference == "zone" else (VelocityCommand(0, -0.02),)
        wind = (
            -0.2
            if reference == "zone"
            and any(
                a.violated
                for a in snapshot.sample.assessments
                if a.hazard_id.startswith("zone:")
            )
            else 0.18
            if reference == "zone"
            else 0.05
        )
        divergent.config = replace(config.contact.wind.actuation, commands=commands)
        divergent.wind_config = replace(
            config.contact.wind, baseline_force_x_world_n=wind, gust=None
        )
        history = divergent.advance_safety(history_steps)
        assert history[-1] != expected[history_steps]
        divergent.config, divergent.wind_config = (
            config.contact.wind.actuation,
            config.contact.wind,
        )
        for target in (fresh, divergent, fresh):
            target.restore_safety(snapshot)
            actual = target.advance_safety(count - k)
            assert actual == expected[k:], (reference, k)
            check_contact_momentum(config.contact, [s.contact for s in actual])
        assert snapshot.sample == expected[k]
    print(simulation_device, reference, "safety capture steps", sorted(captures))


@pytest.mark.parametrize("fault", ["events", "exposure", "minimum", "phase"])
def test_omitted_evaluator_history_is_detected_in_actual_continuation(
    simulation_device: str, fault: str
) -> None:
    config = safety_reference(
        "seat" if fault == "phase" else "zone", device=simulation_device, steps=650
    )
    source = _SafetyScene(config)
    source.advance_safety(600)
    snapshot = source.capture_safety()
    expected = source.advance_safety(50)
    target = _SafetyScene(config)
    target.restore_safety(snapshot)
    sample = target.safety_sample
    if fault == "events":
        sample = replace(sample, events=())
    elif fault == "phase":
        sample = replace(sample, seat_permission=False, phase="approach")
    else:
        assessments = []
        for a in sample.assessments:
            if fault == "minimum":
                a = replace(a, minimum=None)
            elif a.exposure is not None:
                a = replace(
                    a, exposure=replace(a.exposure, sampled_s=0, continuous_s=0)
                )
            assessments.append(a)
        sample = replace(sample, assessments=tuple(assessments))
    target.safety_sample = sample
    actual = target.advance_safety(50)
    assert [s.contact for s in actual] == [s.contact for s in expected]
    assert actual[-1] != expected[-1]


@pytest.mark.parametrize(
    "fault", ["threshold", "zone", "nonfinite", "missing", "revision"]
)
def test_safety_snapshot_rejection_precedes_destination_mutation(
    simulation_device: str, fault: str
) -> None:
    config = safety_reference(device=simulation_device, steps=4)
    snapshot = capture_safety(config, 2)
    target = _SafetyScene(config)
    if fault == "threshold":
        snapshot = capture_safety(
            replace(
                config, thresholds=replace(config.thresholds, normal_speed_m_s=0.01)
            ),
            2,
        )
    elif fault == "zone":
        snapshot = capture_safety(
            replace(config, zones=(ExclusionZone("other", BoxGeometry()),)), 2
        )
    elif fault == "nonfinite":
        snapshot = replace(
            snapshot, _sample=replace(snapshot.sample, native_time_s=float("nan"))
        )
    elif fault == "missing":
        snapshot = replace(snapshot, _contact=None)
    else:
        snapshot = replace(snapshot, _revision=99)
    with pytest.raises(ValueError):
        target.restore_safety(snapshot)
    assert target.advance_safety(4) == simulate_safety(config)


def test_public_checkpoint_initial_final_budget_and_no_persistence(
    simulation_device: str,
) -> None:
    config = safety_reference(device=simulation_device, steps=3)
    expected = simulate_safety(config)
    for k in (0, 1, 2, 3):
        snapshot = capture_safety(config, k)
        assert continue_safety(snapshot) == expected[k:]
        assert continue_safety(snapshot, steps=0) == [snapshot.sample]
        with pytest.raises(ValueError, match="budget"):
            continue_safety(snapshot, steps=4 - k)
        with pytest.raises(TypeError, match="in-memory"):
            pickle.dumps(snapshot)


def test_actual_zero_budget_fresh_probe_preserves_initial_unavailable_observations(
    simulation_device: str,
) -> None:
    config = safety_reference(device=simulation_device, steps=0)
    report = run_safety_probe(SafetyProbeConfig(config, 0))
    assert report.passed and report.replay.identical and report.restore.identical
    assert len(report.reference_samples) == len(report.restored_samples) == 1
    initial = report.restored_samples[0]
    assert initial.contact.contacts is None
    assert initial.landings == ()
    assert all(
        a.exposure is None or a.exposure.sampled_s == 0 for a in initial.assessments
    )
    assert continue_safety(capture_safety(config, 0)) == [initial]


def test_simultaneous_rim_seat_and_short_removal_restore_all_hazards(
    simulation_device: str,
) -> None:
    base = safety_reference(device=simulation_device, steps=600)
    config = replace(base, contact=replace(base.contact, fixture_offset_x_m=0.021))
    expected = simulate_safety(config)
    simultaneous = [
        s
        for s in expected
        if len({p.surface for p in s.contact.contacts or () if p.normal_force_n > 0})
        > 1
    ]
    assert simultaneous
    assert any(
        e.removal_bracket_s is not None
        for e in expected[-1].events
        if e.hazard_id == "forbidden-contact"
    )
    assert any(
        abs(
            p.relative_normal_velocity_m_s
            - sum(
                p.normal_towards_payload_world[i]
                * expected[
                    s.contact.wind.actuation.step_index - 1
                ].contact.wind.actuation.velocity_world_m_s[i]
                for i in range(3)
            )
        )
        > 0.001
        for s in simultaneous
        for p in s.contact.contacts or ()
    )  # Rotation makes a point observation different from COM velocity.
    captures = {0, 599, 600, simultaneous[0].contact.wind.actuation.step_index}
    for event in expected[-1].events:
        for bracket in (event.onset_bracket_s, event.removal_bracket_s):
            if bracket:
                captures.update(
                    min(600, round(t / 0.002) + (event.first.stage == "native-force"))
                    for t in bracket
                    if t is not None
                )
    source, target = _SafetyScene(config), _SafetyScene(config)
    target.advance_safety(450)
    for k in sorted(captures):
        source.advance_safety(k - source.sample.step_index)
        snapshot = source.capture_safety()
        for _ in range(2):
            target.restore_safety(snapshot)
            actual = target.advance_safety(600 - k)
            assert actual == expected[k:], k
            check_contact_momentum(config.contact, [s.contact for s in actual])


def test_stale_solver_and_recording_workspace_do_not_change_safety_continuation(
    simulation_device: str,
) -> None:
    config = safety_reference("release", device=simulation_device, steps=1250)
    source = _SafetyScene(config)
    source.advance_safety(1100)
    snapshot = source.capture_safety()
    expected = source.advance_safety(150)
    target = _SafetyScene(config)
    target.advance_safety(750)
    target.restore_safety(snapshot)
    d = target.solver.mj_data if simulation_device == "cpu" else target.solver.mjw_data
    if simulation_device == "cpu":
        d.contact.pos[:] = 99
        d.efc_force[:] = 99
        d.qacc[:] = 99
    else:
        d.contact.pos.fill_(99)
        d.efc.force.fill_(99)
        d.qacc.fill_(99)
    target.current.body_f.fill_(99)
    target.following.body_f.fill_(99)
    target.history = []  # Recorder transcript is not evaluator state.
    assert target.advance_safety(150) == expected


def test_native_restore_failure_keeps_snapshot_reusable_but_destination_unusable(
    simulation_device: str,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from typing import Any

    import mujoco
    import mujoco_warp

    from brics.examples.free_fall import SimulationError

    config = safety_reference(device=simulation_device, steps=3)
    snapshot = capture_safety(config, 1)
    target = _SafetyScene(config)
    failure = RuntimeError("injected native restore write failure")

    def fail(*args: Any, **kwargs: Any) -> None:
        raise failure

    with monkeypatch.context() as patch:
        patch.setattr(
            mujoco if simulation_device == "cpu" else mujoco_warp,
            "mj_setState" if simulation_device == "cpu" else "set_state",
            fail,
        )
        with pytest.raises(RuntimeError) as caught:
            target.restore_safety(snapshot)
        assert caught.value is failure
    with pytest.raises(SimulationError, match="unusable"):
        target.advance_safety(1)
    assert continue_safety(snapshot) == simulate_safety(config)[1:]


@pytest.mark.parametrize(
    "capture,force,stale_open,source_open",
    [(900, 0.18, True, False), (500, -0.2, False, True)],
)
def test_opposite_open_zone_histories_restore_the_complete_original_future(
    simulation_device: str,
    capture: int,
    force: float,
    stale_open: bool,
    source_open: bool,
) -> None:
    config = safety_reference("zone", device=simulation_device)
    source = _SafetyScene(config)
    source.advance_safety(capture)
    snapshot = source.capture_safety()
    expected = source.advance_safety(config.contact.wind.actuation.steps - capture)
    target = _SafetyScene(config)
    target.wind_config = replace(config.contact.wind, baseline_force_x_world_n=force)
    history = target.advance_safety(550)
    assert (
        any(e.is_open for e in history[-1].events if e.hazard_id.startswith("zone:"))
        == stale_open
    )
    assert (
        any(
            e.is_open for e in snapshot.sample.events if e.hazard_id.startswith("zone:")
        )
        == source_open
    )
    assert history[-1].assessments != snapshot.sample.assessments
    target.wind_config = config.contact.wind
    target.restore_safety(snapshot)
    assert (
        target.advance_safety(config.contact.wind.actuation.steps - capture) == expected
    )
    if not source_open:
        assert not any(
            m.violating
            for s in expected
            for m in s.margins
            if m.hazard_id.startswith("zone:")
        )
