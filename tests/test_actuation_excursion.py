"""Realised suspension angles from private Newton initial states, without settling."""

from math import acos, atan2, cos, dist, hypot, nextafter, pi, sin, tan, ulp

import pytest

from brics.examples.actuation import ActuationConfig, ActuationSample, _ActuationScene
from brics.examples.free_fall import SimulationError
from brics.examples.safety import _SafetyScene, safety_reference

_Vector = tuple[float, float, float]


def _initialise(
    scene: _ActuationScene,
    position: _Vector,
    velocity: _Vector = (0, 0, 0),
    *,
    support_z_m: float = 0,
    support_speed_m_s: float = 0,
) -> None:
    """Set the slide and free joint in world coordinates before sampling boundary 0."""
    import newton

    model, state = scene.model, scene.current
    joint = next(
        i for i, name in enumerate(model.joint_label) if name.endswith("/payload_free")
    )
    i = int(model.joint_q_start.numpy()[joint])
    j = int(model.joint_qd_start.numpy()[joint])
    q = state.joint_q.numpy().copy()
    qd = state.joint_qd.numpy().copy()
    q[scene.q_index] = support_z_m
    qd[scene.qd_index] = support_speed_m_s
    q[i : i + 3] = position
    qd[j : j + 3] = velocity
    state.joint_q.assign(q)
    state.joint_qd.assign(qd)
    newton.eval_fk(model, state.joint_q, state.joint_qd, state)


def _inclination(scene: _ActuationScene) -> float:
    # Read even a rejected endpoint without consulting the previous valid sample.
    poses = scene.current.body_q.numpy()
    support = tuple(map(float, poses[scene.anchor, :3]))
    payload = tuple(map(float, poses[scene.payload, :3]))
    length = dist(payload, support)
    assert 1 < length < 1.005
    return acos((support[2] - payload[2]) / length)


@pytest.mark.parametrize(
    "dx,dy,angle",
    [(1, 0, 0.11), (0, -1, 0.11), (0.6, 0.8, 0.11), (-0.8, 0.6, 0.11), (0, 0, pi)],
    ids=["x", "negative-y", "oblique", "swapped", "upward"],
)
def test_excessive_initial_inclination_is_rejected_in_every_direction(
    simulation_device: str, dx: float, dy: float, angle: float
) -> None:
    scene = _ActuationScene(ActuationConfig(device=simulation_device, steps=0))
    horizontal = 1.0004 * sin(angle)
    # For the oblique cases both individual planar angles are below 0.1 rad.
    _initialise(scene, (dx * horizontal, dy * horizontal, -1.0004 * cos(angle)))
    assert _inclination(scene) > 0.1
    with pytest.raises(SimulationError, match=r"at 0\.0 s") as caught:
        scene._sample(0)
    assert caught.value.unsupported_excursion


@pytest.mark.parametrize(
    "dx,dy", [(-1, 0), (0, 1), (0.6, -0.8)], ids=["negative-x", "y", "oblique"]
)
@pytest.mark.parametrize(
    "speed,dt",
    [(0.1, 0.002), (-0.1, 0.002), (0.1, 0.001)],
    ids=["outward", "inward", "outward-fine"],
)
def test_only_an_out_of_bounds_endpoint_invalidates_the_scene(
    simulation_device: str, dx: float, dy: float, speed: float, dt: float
) -> None:
    config = ActuationConfig(device=simulation_device, steps=1, time_step_s=dt)
    scene = _ActuationScene(config)
    s, c = sin(0.0999), cos(0.0999)
    _initialise(
        scene,
        (1.0004 * s * dx, 1.0004 * s * dy, -1.0004 * c),
        (speed * c * dx, speed * c * dy, speed * s),
    )
    initial = scene.sample = scene._sample(0)
    assert initial.tension_n is None
    assert _inclination(scene) < 0.1
    if speed > 0 and dt == 0.002:
        with pytest.raises(SimulationError, match=r"at 0\.002 s") as caught:
            scene.advance(1)
        assert caught.value.unsupported_excursion
        assert _inclination(scene) > 0.1
        assert scene.sample == initial
        with pytest.raises(SimulationError, match="unusable"):
            scene.capture()
    else:
        start, end = scene.advance(1)
        assert start == initial
        assert end.time_s == dt and end.tension_time_s == 0
        assert _inclination(scene) < 0.1
    assert scene.solver._step == 1
    velocity = scene.current.body_qd.numpy()[scene.payload, :3]
    assert hypot(*velocity) < 0.3


def test_adjacent_native_positions_straddle_the_limit(simulation_device: str) -> None:
    import numpy as np

    scene = _ActuationScene(ActuationConfig(device=simulation_device, steps=0))
    # Here the nominal 0.1 rad pose rounds just outside. Its immediate float32
    # neighbour towards the vertical is inside. Check both realised directions.
    y = np.float32(1.0004 * sin(0.1))
    z = -1.0004 * cos(0.1)
    _initialise(scene, (0, float(np.nextafter(y, np.float32(0))), z))
    assert _inclination(scene) < 0.1
    assert scene._sample(0).step_index == 0
    _initialise(scene, (0, float(y), z))
    assert _inclination(scene) > 0.1
    with pytest.raises(SimulationError) as caught:
        scene._sample(0)
    assert caught.value.unsupported_excursion


@pytest.mark.parametrize("support_z,angle", [(0.05, 0.098), (-0.05, 0.102)])
def test_radial_motion_uses_the_moving_support_as_origin(
    simulation_device: str, support_z: float, angle: float
) -> None:
    scene = _ActuationScene(ActuationConfig(device=simulation_device, steps=1))
    # The world origin would give the opposite decision in each case.
    s, c = sin(angle), cos(angle)
    _initialise(
        scene,
        (0, 1.0004 * s, support_z - 1.0004 * c),
        (0, 0.01 * s, 0.03 - 0.01 * c),
        support_z_m=support_z,
        support_speed_m_s=0.03,
    )
    if angle > 0.1:
        assert _inclination(scene) > 0.1
        with pytest.raises(SimulationError) as caught:
            scene._sample(0)
        assert caught.value.unsupported_excursion
    else:
        assert _inclination(scene) < 0.1
        scene.sample = scene._sample(0)
        start, end = scene.advance(1)
        assert end.anchor_position_world_m[2] > start.anchor_position_world_m[2]
        assert _inclination(scene) < 0.1


def test_compared_angle_accepts_equality_but_not_the_next_float(
    simulation_device: str,
) -> None:
    scene = _ActuationScene(ActuationConfig(device=simulation_device, steps=0))
    # A nominal angle alone cannot select equality after float32 transfer.
    # Hold the represented payload fixed and solve for the small slide offset
    # on the cone. One ulp of payload Z either way changes the compared angle.
    _initialise(scene, (0, 1.0004 * sin(0.1), -1.0004 * cos(0.1)))
    _, y, z = map(float, scene.current.body_q.numpy()[scene.payload, :3])
    centre = z + y / tan(0.1)
    for shift, expected in (
        (ulp(z), nextafter(0.1, 0)),
        (0, 0.1),
        (-ulp(z), nextafter(0.1, 1)),
    ):
        _initialise(scene, (0, y, z), support_z_m=centre + shift)
        support_z = float(scene.current.body_q.numpy()[scene.anchor, 2])
        # In this positive Y plane the signed angle is the inclination.
        assert atan2(y, support_z - z) == expected
        if expected <= 0.1:
            assert scene._sample(0).step_index == 0
        else:
            with pytest.raises(SimulationError) as caught:
                scene._sample(0)
            assert f"polar_angle_rad={expected}" in str(caught.value)


def test_rejected_line_angle_never_enters_placement_history(
    simulation_device: str,
) -> None:
    class CrossingScene(_SafetyScene):
        def _sample(self, step_index: int) -> ActuationSample:
            if step_index == 0:
                # Initialise before the wind, contact and assessment caches exist.
                s, c = sin(0.0999), cos(0.0999)
                _initialise(self, (0, 1.0004 * s, -1.0004 * c), (0, 0.1 * c, 0.1 * s))
            return super()._sample(step_index)

    scene = CrossingScene(safety_reference("hold", device=simulation_device, steps=1))
    initial = scene.safety_sample
    assert 0.025 < initial.swing.polar_angle_rad < 0.1
    assert any(a.hazard_id == "swing-angle" and a.violated for a in initial.assessments)
    with pytest.raises(SimulationError, match="polar_angle_rad=") as caught:
        scene.advance_safety(1)
    assert caught.value.unsupported_excursion
    assert _inclination(scene) > 0.1
    assert scene.failure_status == "unsupported excursion"
    assert scene.sample == initial.contact.wind.actuation
    assert scene.wind_sample == initial.contact.wind
    assert scene.contact_sample == initial.contact
    assert scene.history == [initial]
    with pytest.raises(SimulationError, match="unusable"):
        scene.capture_safety()
