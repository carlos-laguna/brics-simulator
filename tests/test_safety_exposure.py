"""Constructed placement observations for exact sampled interval patterns."""

from dataclasses import replace
from fractions import Fraction

import pytest

from brics._placement_safety import PlacementGeometry, evaluate_boundary
from brics.examples import safety
from brics.examples.contact import ContactPoint, ContactSample, contact_reference
from brics.safety import SafetyConfig, SafetySample
from tests.test_contact_probe import samples as contact_samples
from tests.test_safety_evaluator import geometry, row


def _rim_point() -> ContactPoint:
    """A closed candidate without loading or relative motion."""
    points = contact_samples()[1].contacts
    assert points
    return replace(
        points[0],
        surface="rim_x_pos",
        geom_names=("rim_x_pos", "box"),
        point_world_m=(0.07, 0, -1.0604),
        signed_distance_m=-1e-9,
        normal_force_n=0,
        force_on_payload_world_n=(0, 0, 0),
        impulse_on_payload_world_n_s=(0, 0, 0),
        payload_point_velocity_world_m_s=(0, 0, 0),
        relative_velocity_world_m_s=(0, 0, 0),
        relative_normal_velocity_m_s=0,
    )


def _check_runs(sample: SafetySample, active: str, dt: float) -> None:
    # Each zero separates runs, including an empty suffix at an inactive end.
    runs = active.split("0")
    assessment = next(
        a for a in sample.assessments if a.hazard_id == "forbidden-contact"
    )
    exposure = assessment.exposure
    assert exposure is not None
    assert exposure.observed_duration_s == len(active) * dt
    assert exposure.sampled_s == active.count("1") * dt
    assert exposure.continuous_s == len(runs[-1]) * dt
    assert exposure.maximum_continuous_s == max(map(len, runs)) * dt


@pytest.mark.parametrize("dt", [0.001, 0.002], ids=["1ms", "2ms"])
@pytest.mark.parametrize(
    "endpoints,native,active",
    [
        pytest.param("100", "01", "11", id="geometry-to-native"),
        pytest.param("010", "10", "11", id="native-to-geometry"),
        pytest.param("110", "00", "11", id="geometry-exit"),
        pytest.param("000", "11", "11", id="native-only"),
        pytest.param("110", "11", "11", id="overlap"),
        pytest.param("010", "01", "01", id="final-overlap"),
        pytest.param("1000", "001", "101", id="gap"),
        pytest.param("1000", "010", "110", id="inactive-end"),
        pytest.param("001", "00", "00", id="final-endpoint"),
        pytest.param("000", "01", "01", id="final-native"),
        pytest.param("10100", "0101", "1111", id="alternating"),
        pytest.param("11010", "0000", "1101", id="shorter-re-entry"),
        pytest.param("0", "", "", id="initial-clear"),
        pytest.param("1", "", "", id="initial-overlap"),
        pytest.param("00", "0", "0", id="clear-interval"),
        pytest.param("10", "0", "1", id="initial-only"),
    ],
)
def test_forbidden_runs_cover_completed_intervals(
    endpoints: str, native: str, active: str, dt: float
) -> None:
    config = SafetyConfig(
        contact_reference(steps=len(native), time_step_s=dt), zones=()
    )
    tray = geometry()
    point = _rim_point()
    previous = None
    for i, flag in enumerate(endpoints):
        # Straddle the inner rim face by 1 nm with an overlap in Z.
        x = 0.02 + (1e-9 if flag == "1" else -1e-9)
        packet = row(i, x=x, z=-1.010400001, time_step_s=dt)
        candidate = i > 0 and native[i - 1] == "1"
        if candidate:
            packet = replace(packet, contacts=(point,))
        sample = evaluate_boundary(config, tray, packet, i * dt, previous)
        previous = sample
        assert not sample.landings
        margins = {
            m.channel_id: m
            for m in sample.margins
            if m.hazard_id == "forbidden-contact"
        }
        geometric = margins["geometry:rim_x_pos"]
        force = margins["native:rim_x_pos"]
        gap = Fraction(0.08) - Fraction(0.01) - Fraction(x) - Fraction(0.05)
        assert geometric.value == float(gap)
        assert geometric.violating == (flag == "1")
        assert geometric.time_s == force.reporting_time_s == i * dt
        assert geometric.stage == "endpoint" and force.stage == "native-force"
        assert force.time_s == ((i - 1) * dt if i else None)
        assert force.available == (i > 0)
        assert force.applicable == candidate
        assert force.violating is (True if candidate else None)
        assert not any(
            m.violating for key, m in margins.items() if not key.endswith("rim_x_pos")
        )
        _check_runs(sample, active[:i], dt)


def test_switching_rims_preserves_the_run_but_keeps_separate_events() -> None:
    config = SafetyConfig(contact_reference(steps=2), zones=())
    point = replace(
        _rim_point(),
        surface="rim_x_neg",
        geom_names=("rim_x_neg", "box"),
        signed_distance_m=0.0,
        point_world_m=(-0.07, 0, -1.0604),
    )
    first = evaluate_boundary(config, geometry(), row(0, x=0.08, z=-1.011), 0)
    middle = evaluate_boundary(config, geometry(), row(1), 0.002, first)
    assert not any(e.is_open for e in middle.events)
    final = evaluate_boundary(
        config, geometry(), replace(row(2), contacts=(point,)), 0.004, middle
    )
    left, right = (e for e in final.events if e.hazard_id == "forbidden-contact")
    assert left.channel_id == "geometry:rim_x_pos" and not left.is_open
    assert left.removal_bracket_s == (0, 0.002)
    assert right.channel_id == "native:rim_x_neg" and right.is_open
    assert right.onset_bracket_s == (0, 0.002)
    assert right.first_contact_points == (point,)
    assert left.exposure_s == right.exposure_s == 0.002
    clearance = next(
        a.exposure for a in final.assessments if a.hazard_id == "clearance"
    )
    assert clearance is not None and clearance.sampled_s == 0.002
    assert clearance.continuous_s == 0
    _check_runs(final, "11", 0.002)


@pytest.mark.parametrize(
    "endpoints,native,active",
    [
        pytest.param("100", "01", "11", id="geometry-to-native"),
        pytest.param("010", "10", "11", id="native-to-geometry"),
        pytest.param("110", "11", "11", id="overlap"),
        pytest.param("1000", "001", "101", id="gap"),
    ],
)
def test_checkpoint_carries_sampled_run_between_constructed_observations(
    simulation_device: str,
    monkeypatch: pytest.MonkeyPatch,
    endpoints: str,
    native: str,
    active: str,
) -> None:
    # Keep the held scene, solver, clocks and snapshot path real. Substitute
    # only copied observations. The engine itself never touches this rim.
    config = safety.safety_reference(
        "hold", device=simulation_device, steps=len(native)
    )
    observe = safety._SafetyScene._observe_contact

    def observe_contact(
        scene: safety._SafetyScene, step: int, native_time: float | None
    ) -> ContactSample:
        packet = observe(scene, step, native_time)
        if step and native[step - 1] == "1":
            assert packet.contacts == ()
            return replace(packet, contacts=(_rim_point(),))
        return packet

    def measure(
        config: SafetyConfig,
        tray: PlacementGeometry,
        packet: ContactSample,
        time_s: float,
        previous: SafetySample | None,
    ) -> SafetySample:
        i = packet.wind.actuation.step_index
        if endpoints[i] == "1":
            # Move only the evaluator's copy of the positive X rim into the box.
            fixture = tuple(
                (
                    name,
                    replace(box, centre_world_m=(0.059, 0, -1.055))
                    if name == "rim_x_pos"
                    else box,
                )
                for name, box in tray.fixture
            )
            tray = replace(tray, fixture=fixture)
        return evaluate_boundary(config, tray, packet, time_s, previous)

    monkeypatch.setattr(safety._SafetyScene, "_observe_contact", observe_contact)
    monkeypatch.setattr(safety, "evaluate_boundary", measure)
    expected = safety.simulate_safety(config)
    checkpoint = safety.capture_safety(config, 1)
    restored = safety.continue_safety(checkpoint)
    assert restored == expected[1:]
    assert restored[0] == checkpoint.sample
    for i, sample in enumerate([expected[0], *restored]):
        flags = {
            m.channel_id
            for m in sample.margins
            if m.hazard_id == "forbidden-contact" and m.violating
        }
        assert ("geometry:rim_x_pos" in flags) == (endpoints[i] == "1")
        assert ("native:rim_x_pos" in flags) == (i > 0 and native[i - 1] == "1")
        _check_runs(sample, active[:i], config.contact.wind.actuation.time_step_s)
