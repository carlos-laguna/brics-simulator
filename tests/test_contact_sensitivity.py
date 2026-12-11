"""Predeclared 1/2 ms and numerical contact-time sensitivity, using native physics."""

from dataclasses import asdict
from math import acos, sqrt
from typing import Any

import pytest

from brics.examples.contact import ContactSample, contact_reference, simulate_contact
from tests.test_contact_reference import check_contact_momentum


def metrics(samples: list[ContactSample]) -> dict[str, Any]:
    """Keep physical metrics separate from exact continuation comparisons."""
    rows = samples[1:]
    events = samples[-1].events
    return {
        "outcome": samples[-1].outcome,
        "onsets_s": [e.onset_bracket_s for e in events],
        "removals_s": [e.removal_bracket_s for e in events],
        "normal_impulse_n_s": sum(e.normal_impulse_n_s for e in events),
        "peak_aggregate_n": max(
            sum(c.normal_force_n for c in s.contacts or ()) for s in rows
        ),
        "peak_point_n": max(
            (c.normal_force_n for s in rows for c in s.contacts or ()), default=0
        ),
        "max_penetration_m": max(
            (max(0, -c.signed_distance_m) for s in rows for c in s.contacts or ()),
            default=0,
        ),
        "max_rotation_rad": max(
            2 * acos(min(1, abs(s.wind.actuation.rotation_world_wxyz[0]))) for s in rows
        ),
        "max_angular_speed_rad_s": max(
            sqrt(sum(v * v for v in s.wind.actuation.angular_velocity_world_rad_s))
            for s in rows
        ),
        "multiplicities": sorted({len(s.contacts or ()) for s in rows}),
        "tension_range_n": [
            min(s.wind.actuation.tension_n for s in rows),
            max(s.wind.actuation.tension_n for s in rows),
        ],
        "effort_range_n": [
            min(s.wind.actuation.actuator_effort_n for s in rows),
            max(s.wind.actuation.actuator_effort_n for s in rows),
        ],
        "final_dwell_s": samples[-1].seating_dwell_s,
        "final_payload_speed_m_s": sqrt(
            sum(v * v for v in samples[-1].wind.actuation.velocity_world_m_s)
        ),
        "final_angular_speed_rad_s": sqrt(
            sum(v * v for v in samples[-1].wind.actuation.angular_velocity_world_rad_s)
        ),
        "events": [asdict(e) for e in events],
    }


@pytest.mark.parametrize("reference", ["seat", "rim", "release"])
def test_contact_time_step_and_fixed_parameter_sensitivity(
    simulation_device: str, reference: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    import json

    from brics.examples import contact

    base_config = contact_reference(reference, device=simulation_device)
    base = simulate_contact(base_config)
    expected = metrics(base)
    results = {"baseline": expected}
    variants = [(0.001, 0.02)]
    if reference == "seat":
        variants += [(0.002, 0.016), (0.002, 0.024)]
    for dt, tau in variants:
        monkeypatch.setattr(contact, "_CONTACT_SOLREF", (tau, 1.0))
        config = contact_reference(reference, device=simulation_device, time_step_s=dt)
        samples = simulate_contact(config)
        actual = metrics(samples)
        results[f"dt={dt},tau={tau}"] = actual
        assert actual["outcome"] == expected["outcome"]
        assert len(actual["onsets_s"]) == len(expected["onsets_s"])
        for left, right in zip(actual["onsets_s"], expected["onsets_s"], strict=True):
            assert left[-1] == pytest.approx(right[-1], abs=0.01)
        for left, right in zip(
            actual["removals_s"], expected["removals_s"], strict=True
        ):
            if left is not None and right is not None:
                assert left[-1] == pytest.approx(right[-1], abs=0.01)
            else:
                assert left == right
        assert actual["peak_aggregate_n"] == pytest.approx(
            expected["peak_aggregate_n"], rel=0.3
        )
        assert actual["normal_impulse_n_s"] == pytest.approx(
            expected["normal_impulse_n_s"], rel=0.05
        )
        assert actual["max_penetration_m"] < 0.002
        if reference == "seat":
            assert actual["final_dwell_s"] >= 0.5
        check_contact_momentum(config, samples)
    print(
        json.dumps(
            {"device": simulation_device, "reference": reference, "metrics": results},
            sort_keys=True,
        )
    )
