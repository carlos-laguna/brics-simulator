"""Failure contracts; physics fault injections follow an actual native step."""

import builtins
from typing import Any

import pytest

from brics.examples import actuation
from brics.examples.actuation import (
    ActuationConfig,
    VelocityCommand,
    simulate_actuation,
)
from brics.examples.free_fall import SimulationError


@pytest.mark.parametrize("missing", ["newton", "warp", "mujoco", "mujoco_warp"])
def test_missing_runtime_retains_installation_hint(
    monkeypatch: pytest.MonkeyPatch, missing: str
) -> None:
    original = builtins.__import__

    def load(name: str, *args: Any, **kwargs: Any) -> Any:
        if name == missing:
            raise ModuleNotFoundError(name, name=name)
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", load)
    with pytest.raises(SimulationError, match=r"brics\[newton\]"):
        simulate_actuation(ActuationConfig(steps=0))


def test_invalid_configuration_fails_before_engine(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    original = builtins.__import__

    def load(name: str, *args: Any, **kwargs: Any) -> Any:
        if name in ("newton", "warp", "mujoco", "mujoco_warp"):
            raise AssertionError("engine imported")
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", load)
    with pytest.raises(TypeError):
        simulate_actuation(None)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        actuation.capture_actuation(None, 0)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        actuation.continue_actuation(None)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    "fault",
    [
        "pose",
        "velocity",
        "clock",
        "tension",
        "zero-tension",
        "effort",
        "native-input",
        "travel",
        "negative-limit",
    ],
)
def test_invalid_actual_engine_result_fails_explicitly(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    import newton

    original = newton.solvers.SolverMuJoCo.step

    def corrupt(
        self: Any, current: Any, following: Any, control: Any, contacts: Any, dt: float
    ) -> None:
        original(self, current, following, control, contacts, dt)
        data = self.mj_data if simulation_device == "cpu" else self.mjw_data
        if fault == "pose":
            following.body_q.fill_(float("nan"))
        elif fault == "velocity":
            following.body_qd.fill_(float("inf"))
        elif fault == "travel":
            following.joint_q.fill_(0.2)
        elif simulation_device == "cpu":
            if fault == "clock":
                data.time += 1
            elif fault == "tension":
                data.efc_force[:] = float("nan")
            elif fault == "zero-tension":
                data.efc_force[:] = 0
            elif fault == "effort":
                data.actuator_force[:] = 100
            elif fault == "native-input":
                data.ctrl[:] = float("nan")
            else:
                data.efc_type[:] = 3  # mjCNSTR_LIMIT_JOINT
                data.efc_id[:] = 0
                data.efc_force[:] = -1
        else:
            if fault == "clock":
                data.time.fill_(1)
            elif fault == "tension":
                data.efc.force.fill_(float("nan"))
            elif fault == "zero-tension":
                data.efc.force.zero_()
            elif fault == "effort":
                data.actuator_force.fill_(100)
            elif fault == "native-input":
                data.ctrl.fill_(float("nan"))
            else:
                data.efc.type.fill_(3)
                data.efc.id.zero_()
                data.efc.force.fill_(-1)

    monkeypatch.setattr(newton.solvers.SolverMuJoCo, "step", corrupt)
    with pytest.raises(SimulationError):
        simulate_actuation(ActuationConfig(device=simulation_device, steps=2))


def test_native_write_failure_poisoning_and_snapshot_reuse(
    simulation_device: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    import mujoco
    import mujoco_warp

    config = ActuationConfig(
        device=simulation_device, steps=20, commands=(VelocityCommand(0, 0.05),)
    )
    checkpoint = actuation.capture_actuation(config, 10)
    destination = actuation._ActuationScene(config)
    error = RuntimeError("native restore failed")

    def fail(*args: Any, **kwargs: Any) -> None:
        raise error

    with monkeypatch.context() as patch:
        patch.setattr(
            mujoco if simulation_device == "cpu" else mujoco_warp,
            "mj_setState" if simulation_device == "cpu" else "set_state",
            fail,
        )
        with pytest.raises(RuntimeError) as caught:
            destination.restore(checkpoint)
        assert caught.value is error
    with pytest.raises(SimulationError, match="unusable"):
        destination.advance(1)
    assert actuation.continue_actuation(checkpoint) == simulate_actuation(config)[10:]


def test_nonfinite_native_input_fails_capture_and_persistence_is_refused(
    simulation_device: str,
) -> None:
    import pickle

    scene = actuation._ActuationScene(
        ActuationConfig(device=simulation_device, steps=10)
    )
    checkpoint = scene.capture()
    with pytest.raises(TypeError, match="in-memory"):
        pickle.dumps(checkpoint)
    scene.control.mujoco.ctrl.fill_(float("nan"))
    with pytest.raises(SimulationError, match="Non-finite"):
        scene.capture()


def test_unsupported_callbacks_and_changed_model_reject_before_mutation(
    simulation_device: str,
) -> None:
    import mujoco

    config = ActuationConfig(device=simulation_device, steps=10)
    checkpoint = actuation.capture_actuation(config, 1)
    target = actuation._ActuationScene(config)
    target.solver.mj_model.actuator_gainprm[0, 0] += 1
    with pytest.raises(ValueError, match="Incompatible"):
        target.restore(checkpoint)
    target.solver.mj_model.actuator_gainprm[0, 0] -= 1
    mujoco.set_mjcb_control(lambda model, data: None)
    try:
        with pytest.raises(SimulationError, match="callbacks"):
            target.restore(checkpoint)
    finally:
        mujoco.set_mjcb_control(None)
    assert target.advance(10) == simulate_actuation(config)


def test_unavailable_device_is_never_substituted(simulation_device: str) -> None:
    with pytest.raises(SimulationError, match="unavailable.*No automatic fallback"):
        simulate_actuation(ActuationConfig(device="cuda:999999", steps=0))
