"""Dependency failures and fault injection at the actual engine boundary."""

import builtins
from types import ModuleType
from typing import Any

import pytest

from brics.examples.free_fall import SimulationError
from brics.examples.pendulum import PendulumConfig, simulate_pendulum


@pytest.mark.parametrize("missing", ["newton", "warp", "mujoco", "mujoco_warp"])
def test_missing_dependency_reports_installation_hint(
    monkeypatch: pytest.MonkeyPatch, missing: str
) -> None:
    original = builtins.__import__

    def missing_import(name: str, *args: Any, **kwargs: Any) -> ModuleType:
        if name == "mujoco":
            raise ModuleNotFoundError(name=missing)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", missing_import)
    with pytest.raises(SimulationError, match=r"brics\[newton\]"):
        simulate_pendulum(PendulumConfig(steps=0))


def test_unexpected_import_failure_is_preserved(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    original = builtins.__import__
    failure = ModuleNotFoundError("Backend bug", name="internal_module")

    def broken_import(name: str, *args: Any, **kwargs: Any) -> ModuleType:
        if name == "mujoco":
            raise failure
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", broken_import)
    with pytest.raises(ModuleNotFoundError) as caught:
        simulate_pendulum(PendulumConfig(steps=0))
    assert caught.value is failure


def test_unavailable_device_never_falls_back(monkeypatch: pytest.MonkeyPatch) -> None:
    original = builtins.__import__
    fake = ModuleType("warp")
    fake.get_devices = lambda: ["cpu"]  # type: ignore[attr-defined]

    def without_devices(name: str, *args: Any, **kwargs: Any) -> ModuleType:
        if name in {"newton", "warp", "mujoco", "mujoco_warp"}:
            return fake
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", without_devices)
    with pytest.raises(SimulationError, match="cuda:7.*unavailable.*cpu"):
        simulate_pendulum(PendulumConfig(device="cuda:7", steps=0))


@pytest.mark.parametrize(
    "channel", ["pose", "velocity", "force", "clock", "unloaded", "negative_force"]
)
def test_invalid_engine_result_fails_without_partial_trajectory(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch, channel: str
) -> None:
    # Bounded public inputs cannot deliberately overflow the solver. Run a real
    # step, then inject a fault into its native output; do not fake the physics.
    import newton

    original = newton.solvers.SolverMuJoCo.step

    def corrupt(
        solver: Any,
        state_in: Any,
        state_out: Any,
        control: Any,
        contacts: Any,
        dt: float,
    ) -> None:
        original(solver, state_in, state_out, control, contacts, dt)
        if channel in {"pose", "velocity"}:
            array = state_out.body_q if channel == "pose" else state_out.body_qd
            values = array.numpy()
            values[-1, -1] = float("nan")
            array.assign(values)
        elif simulation_device == "cpu":
            if channel == "clock":
                solver.mj_data.time = float("nan")
            else:
                solver.mj_data.efc_force[:] = (
                    0
                    if channel == "unloaded"
                    else -0.25
                    if channel == "negative_force"
                    else float("nan")
                )
        else:
            array = (
                solver.mjw_data.time
                if channel == "clock"
                else solver.mjw_data.efc.force
            )
            array.fill_(
                0
                if channel == "unloaded"
                else -0.25
                if channel == "negative_force"
                else float("nan")
            )

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", corrupt)
    match = (
        "taut envelope"
        if channel == "unloaded"
        else "taut envelope.*-0.25"
        if channel == "negative_force"
        else "Non-finite|native simulation time"
    )
    with pytest.raises(SimulationError, match=match):
        simulate_pendulum(PendulumConfig(steps=1, device=simulation_device))
