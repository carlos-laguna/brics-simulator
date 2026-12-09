"""Check optional dependencies and explicit device selection without an engine."""

import builtins
from types import ModuleType
from typing import Any

import pytest

from brics.examples.free_fall import FreeFallConfig, SimulationError, simulate_free_fall


@pytest.mark.parametrize("missing", ["newton", "warp"])
def test_missing_engine_explains_how_to_install_extra(
    monkeypatch: pytest.MonkeyPatch, missing: str
) -> None:
    original_import = builtins.__import__

    def import_without_engine(name: str, *args: Any, **kwargs: Any) -> ModuleType:
        if name == "newton":
            raise ModuleNotFoundError(f"No module named '{missing}'", name=missing)
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", import_without_engine)
    with pytest.raises(SimulationError, match=r"brics\[newton\]") as error:
        simulate_free_fall(1.0, 0.0, -9.81, 0.01, 1)
    assert isinstance(error.value.__cause__, ModuleNotFoundError)


def test_unexpected_import_failure_is_preserved(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    original_import = builtins.__import__
    failure = ModuleNotFoundError(
        "Broken backend installation", name="backend_internal"
    )

    def broken_import(name: str, *args: Any, **kwargs: Any) -> ModuleType:
        if name == "newton":
            raise failure
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", broken_import)
    with pytest.raises(ModuleNotFoundError) as error:
        simulate_free_fall(1.0, 0.0, -9.81, 0.01, 1)
    assert error.value is failure


@pytest.mark.parametrize("device", ["", "cuda", "cuda:-1", "automatic", None])
def test_device_must_be_explicit(device: object) -> None:
    with pytest.raises(ValueError, match="cpu.*cuda"):
        FreeFallConfig(device=device)  # type: ignore[arg-type]


def test_unavailable_device_is_not_replaced(monkeypatch: pytest.MonkeyPatch) -> None:
    original_import = builtins.__import__
    warp = ModuleType("warp")
    warp.get_devices = list  # type: ignore[attr-defined]
    newton = ModuleType("newton")

    def import_fake_engines(name: str, *args: Any, **kwargs: Any) -> ModuleType:
        if name == "newton":
            return newton
        if name == "warp":
            return warp
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", import_fake_engines)
    with pytest.raises(SimulationError, match="cuda:7.*unavailable"):
        simulate_free_fall(1.0, 0.0, -9.81, 0.01, 1, device="cuda:7")
