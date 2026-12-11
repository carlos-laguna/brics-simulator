"""Actual-engine continuation references; exact numerical equality is the target."""

from brics.examples import pendulum
from brics.examples.pendulum import PendulumConfig, simulate_pendulum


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
