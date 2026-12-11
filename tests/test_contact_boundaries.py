"""Initial/contact boundaries, finite rim edges and admitted input interactions."""

from dataclasses import replace
from typing import Any

import pytest

from brics.examples.actuation import VelocityCommand
from brics.examples.contact import _ContactScene, contact_reference, simulate_contact
from brics.examples.free_fall import SimulationError
from brics.examples.wind import RectangularGust
from tests.test_contact_reference import check_contact_momentum


@pytest.mark.parametrize("penetration", [0.0, 0.0001, 0.003])
def test_private_initial_touch_overlap_and_invalid_penetration(
    simulation_device: str, penetration: float
) -> None:
    import newton

    config = contact_reference(device=simulation_device, steps=10)
    scene = _ContactScene(config)
    q = scene.current.joint_q.numpy().copy()
    q[scene.q_index] -= 0.02 + penetration
    q[3] -= 0.02 + penetration
    scene.current.joint_q.assign(q)
    newton.eval_fk(
        scene.model, scene.current.joint_q, scene.current.joint_qd, scene.current
    )
    scene.sample = scene._sample(0)
    scene.contact_sample = scene._observe_contact(0, None)
    assert scene.contact_sample.contacts is None and not scene.contact_sample.events
    assert scene.contact_sample.geometry[0].signed_axis_gap_m == pytest.approx(
        -penetration, abs=2e-7
    )
    if penetration > 0.002:
        with pytest.raises(SimulationError, match="Unsupported contact"):
            scene.advance_contact(1)
        with pytest.raises(SimulationError):
            scene.advance_contact(1)
        return
    samples = scene.advance_contact(10)
    assert any(c.normal_force_n > 0 for s in samples for c in s.contacts or ())
    if penetration:
        assert samples[1].events[0].onset_bracket_s == (None, 0.0)
        assert samples[1].contacts[0].signed_distance_m == pytest.approx(
            -penetration, abs=2e-7
        )
    check_contact_momentum(config, samples)


@pytest.mark.parametrize("offset", [0.019, 0.021, -0.021])
def test_grazing_rim_boundary_retains_raw_response(
    simulation_device: str, offset: float
) -> None:
    config = replace(
        contact_reference(device=simulation_device, steps=600),
        fixture_offset_x_m=offset,
    )
    samples = simulate_contact(config)
    surfaces = {e.surface for e in samples[-1].events}
    assert (
        (surfaces == {"seat"})
        if abs(offset) < 0.02
        else any(s.startswith("rim") for s in surfaces)
    )
    assert all(c.signed_distance_m > -0.002 for s in samples for c in s.contacts or ())
    check_contact_momentum(config, samples)


def test_effort_limited_release_with_active_wind_and_coincident_boundaries(
    simulation_device: str,
) -> None:
    config = contact_reference("release", device=simulation_device)
    config = replace(
        config,
        wind=replace(
            config.wind,
            actuation=replace(
                config.wind.actuation,
                effort_limit_n=22,
                commands=(
                    VelocityCommand(0, -0.02),
                    VelocityCommand(505, -0.02),
                    VelocityCommand(1000, 0.05),
                ),
            ),
            gust=RectangularGust(505, 495, 0.1),
        ),
    )
    samples = simulate_contact(config)
    assert any(s.wind.actuation.effort_saturated for s in samples[1001:])
    assert any(s.contacts for s in samples[506:1000])
    assert (
        samples[506].wind.wind_phase == "gust"
        and samples[1001].wind.wind_phase == "after-gust"
    )
    assert samples[-1].phase == "separated" and not samples[-1].contacts
    assert all(not e.is_open for e in samples[-1].events)
    assert all(s.wind.actuation.joint_limit_force_n == 0 for s in samples[1:])
    check_contact_momentum(config, samples)


def test_zero_budget_final_boundary_contact_and_zero_gust(
    simulation_device: str,
) -> None:
    empty = simulate_contact(contact_reference(device=simulation_device, steps=0))
    assert len(empty) == 1 and empty[0].contacts is None
    assert empty[0].outcome == "unsuccessful"
    survey = simulate_contact(contact_reference(device=simulation_device, steps=520))
    onset = next(s.wind.actuation.step_index for s in survey if s.contacts)
    assert onset in (506, 507)  # native device transfer changes the discrete bracket
    config = contact_reference(device=simulation_device, steps=onset)
    plain = simulate_contact(config)
    pulse = simulate_contact(
        replace(
            config, wind=replace(config.wind, gust=RectangularGust(onset - 1, 1, 0))
        )
    )
    assert not any(s.contacts for s in plain[:-1]) and plain[-1].contacts
    assert plain[-1].events[0].is_open and plain[-1].outcome == "unsuccessful"
    assert [s.wind.actuation for s in plain] == [s.wind.actuation for s in pulse]
    assert [s.contacts for s in plain] == [s.contacts for s in pulse]


def test_contact_capacity_failure_is_explicit(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    original = _ContactScene._collision_options

    def small(self: _ContactScene) -> dict[str, Any]:
        return {**original(self), "nconmax": 1}

    monkeypatch.setattr(_ContactScene, "_collision_options", small)
    scene = _ContactScene(contact_reference(device=simulation_device, steps=550))
    if simulation_device == "cpu":
        # CPU uses a dynamic arena. The application cap is independently checked;
        # its native nconmax constructor option does not restrict CPU contacts.
        from brics.examples import contact

        monkeypatch.setattr(contact, "_CONTACT_CAPACITY", 1)
    with pytest.raises(SimulationError, match="capacity|overflow"):
        scene.advance_contact(550)


@pytest.mark.gpu
def test_gpu_contact_filter_callback_rejects_capture_before_mutation() -> None:
    scene = _ContactScene(contact_reference(device="cuda:0", steps=2))
    scene.solver.mjw_model.callback.contactfilter = lambda *args: None
    with pytest.raises(SimulationError, match="callbacks"):
        scene.capture_contact()
