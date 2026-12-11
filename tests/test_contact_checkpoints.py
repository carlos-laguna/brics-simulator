"""Actual engine continuation across formation, dwell, rim response and removal."""

from dataclasses import replace
from itertools import pairwise

import pytest

from brics.examples.actuation import VelocityCommand
from brics.examples.contact import (
    ContactSample,
    _ContactScene,
    capture_contact,
    contact_reference,
    continue_contact,
    simulate_contact,
)
from brics.examples.wind import RectangularGust
from tests.test_contact_reference import check_contact_momentum


@pytest.mark.parametrize("reference", ["seat", "rim", "release"])
def test_exact_contact_replay_full_fresh_divergent_and_reused_continuation(
    simulation_device: str, reference: str
) -> None:
    config = contact_reference(reference, device=simulation_device)
    if reference == "release":
        config = replace(
            config, wind=replace(config.wind, gust=RectangularGust(700, 300, 0.1))
        )
    expected = simulate_contact(config)
    assert simulate_contact(config) == expected
    count = config.wind.actuation.steps
    captures = {0, 1, count // 2, count - 1, count}
    for command in config.wind.actuation.commands:
        captures.update(
            k for k in (command.step_index, command.step_index + 1) if k <= count
        )
    if config.wind.gust:
        for boundary in (
            config.wind.gust.start_step,
            config.wind.gust.start_step + config.wind.gust.duration_steps,
        ):
            captures.update(k for k in (boundary, boundary + 1) if k <= count)
    for a, b in pairwise(expected):
        if len(a.contacts or ()) != len(b.contacts or ()) or a.phase != b.phase:
            captures.update((a.wind.actuation.step_index, b.wind.actuation.step_index))
    source = _ContactScene(config)
    observed: list[ContactSample] = [source.contact_sample]
    snapshots = []
    for k in sorted(captures):
        observed.extend(source.advance_contact(k - source.sample.step_index)[1:])
        checkpoint = source.capture_contact()
        assert source.capture_contact().sample == checkpoint.sample == expected[k]
        snapshots.append(checkpoint)
    assert observed == expected
    for checkpoint in snapshots:
        k = checkpoint.sample.wind.actuation.step_index
        fresh, divergent = _ContactScene(config), _ContactScene(config)
        # Each restore receives an independently engine-driven history. A source
        # contact boundary gets an untouched fixture (held above); a contact-free
        # source gets stale active rim/seat contact, including after release.
        active = bool(checkpoint.sample.contacts)
        history_steps = min(count, 750 if reference != "rim" else 400)
        commands = () if active else (VelocityCommand(0, -0.02),)
        divergent.config = replace(config.wind.actuation, commands=commands)
        divergent.wind_config = replace(
            config.wind, baseline_force_x_world_n=0.05, gust=None
        )
        history = divergent.advance_contact(history_steps)
        assert history[-1].wind != expected[history_steps].wind
        assert bool(history[-1].contacts) != active
        divergent.config, divergent.wind_config = config.wind.actuation, config.wind
        for target in (fresh, divergent, fresh):
            target.restore_contact(checkpoint)
            assert target.contact_sample == expected[k]
            suffix = target.advance_contact(count - k)
            assert suffix == expected[k:], (reference, k)
            assert target.previous_native_time == source.previous_native_time
            check_contact_momentum(config, suffix)
        assert checkpoint.sample == expected[k]
    print(simulation_device, reference, "exact captures", sorted(captures))


def test_public_contact_checkpoint_keeps_original_budget_and_open_events(
    simulation_device: str,
) -> None:
    config = contact_reference("seat", device=simulation_device, steps=700)
    expected = simulate_contact(config)
    for k in (0, 550, 699, 700):
        snapshot = capture_contact(config, k)
        assert snapshot.config == config
        assert continue_contact(snapshot) == expected[k:]
        assert continue_contact(snapshot, steps=0) == [snapshot.sample]
        with pytest.raises(ValueError, match="budget"):
            continue_contact(snapshot, steps=config.wind.actuation.steps - k + 1)


def test_omitted_contact_event_history_changes_future_observations(
    simulation_device: str,
) -> None:
    config = contact_reference("seat", device=simulation_device, steps=600)
    source = _ContactScene(config)
    source.advance_contact(550)
    checkpoint = source.capture_contact()
    expected = source.advance_contact(50)
    target = _ContactScene(config)
    target.restore_contact(checkpoint)
    # Deliberate diagnostic omission after a valid native restore.
    target.contact_sample = replace(target.contact_sample, events=(), seating_dwell_s=0)
    actual = target.advance_contact(50)
    assert actual[-1].wind == expected[-1].wind
    assert actual[-1].events != expected[-1].events


def test_stale_contact_workspace_is_rebuilt_before_use(simulation_device: str) -> None:
    config = contact_reference("release", device=simulation_device, steps=1200)
    source = _ContactScene(config)
    source.advance_contact(1100)
    snapshot = source.capture_contact()
    assert not snapshot.sample.contacts
    expected = source.advance_contact(100)
    target = _ContactScene(config)
    target.advance_contact(750)
    assert target.contact_sample.contacts
    target.restore_contact(snapshot)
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
    assert target.advance_contact(100) == expected


@pytest.mark.parametrize("fault", ["fixture", "sample", "revision", "missing"])
def test_contact_checkpoint_rejection_preserves_destination(
    simulation_device: str, fault: str
) -> None:
    config = contact_reference("seat", device=simulation_device, steps=20)
    snapshot = capture_contact(config, 5)
    target = _ContactScene(config)
    if fault == "fixture":
        snapshot = capture_contact(replace(config, fixture_offset_x_m=0.01), 5)
    elif fault == "sample":
        snapshot = replace(
            snapshot, _sample=replace(snapshot.sample, seating_dwell_s=float("nan"))
        )
    elif fault == "revision":
        snapshot = replace(snapshot, _revision=99)
    else:
        snapshot = replace(snapshot, _wind=None)
    with pytest.raises(ValueError):
        target.restore_contact(snapshot)
    assert target.advance_contact(20) == simulate_contact(config)


def test_full_continuation_across_simultaneous_surfaces_and_rim_removal(
    simulation_device: str,
) -> None:
    config = replace(
        contact_reference("seat", device=simulation_device, steps=600),
        fixture_offset_x_m=0.021,
    )
    expected = simulate_contact(config)
    assert any(
        len({c.surface for c in s.contacts if c.normal_force_n > 0}) > 1
        for s in expected[1:]
    )
    assert any(not e.is_open and e.surface != "seat" for e in expected[-1].events)
    captures = {0, 599, 600}
    for left, right in pairwise(expected):
        if {c.surface for c in left.contacts or ()} != {
            c.surface for c in right.contacts or ()
        } or len(left.contacts or ()) != len(right.contacts or ()):
            captures.update(
                (left.wind.actuation.step_index, right.wind.actuation.step_index)
            )
    source, target = _ContactScene(config), _ContactScene(config)
    target.advance_contact(450)
    for k in sorted(captures):
        source.advance_contact(k - source.sample.step_index)
        snapshot = source.capture_contact()
        for _ in range(2):
            target.restore_contact(snapshot)
            actual = target.advance_contact(600 - k)
            assert actual == expected[k:]
            check_contact_momentum(config, actual)
    assert expected[-1].outcome == "rim-strike"
