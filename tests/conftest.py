"""Select GPU tests explicitly while keeping ordinary pytest runs portable."""

import os

import pytest


def pytest_collection_modifyitems(items: list[pytest.Item]) -> None:
    # Compose enables these tests in the Isaac environment. Native GPU setups
    # can opt in with the same variable. Dependency and device errors then fail.
    if os.environ.get("BRICS_RUN_GPU_TESTS") == "1":
        return

    skip_gpu = pytest.mark.skip(
        reason="GPU tests need the simulation environment. Run ./scripts/test-gpu "
        "or set BRICS_RUN_GPU_TESTS=1 in a configured GPU environment."
    )
    for item in items:
        if item.get_closest_marker("gpu") is not None:
            item.add_marker(skip_gpu)
