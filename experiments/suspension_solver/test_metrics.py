"""Reference examples for report semantics, including absent measurements."""

from .run import _metrics


def _sample(time_s: float, z_m: float, force_n: float | None) -> dict:
    return {
        "time_s": time_s,
        "position_world_m": [0.0, 0.0, z_m],
        "velocity_world_m_s": [0.0, 0.0, 0.0],
        "anchor_position_world_m": [0.0, 0.0, 0.0],
        "line_force_n": force_n,
    }


def test_missing_force_cannot_be_reported_as_zero_impulse() -> None:
    result = _metrics(
        [_sample(0, -1, None), _sample(1, -1, None)],
        {"name": "retension", "time_step_s": 1.0},
        {},
    )
    assert result["tension_impulse_n_s"] is None


def test_hang_screen_uses_settled_window_after_startup() -> None:
    result = _metrics(
        [_sample(0, -1, None), _sample(1, -1.002, 10), _sample(2, -1.0005, 9.81)],
        {"name": "hang", "time_step_s": 1.0, "duration_s": 2.0},
        {},
    )
    assert result["screening"]["extension_below_one_mm"]
    assert result["max_extension_m"] > 0.001


def test_stationary_anchor_cannot_pass_requested_motion() -> None:
    result = _metrics(
        [_sample(0, -1, None), _sample(2, -1, 9.81)],
        {
            "name": "moving_anchor",
            "time_step_s": 2.0,
            "duration_s": 2.0,
            "inputs": {"anchor_velocity_z_m_s": -0.05},
        },
        {},
    )
    assert not result["screening"]["anchor_tracks_command"]
