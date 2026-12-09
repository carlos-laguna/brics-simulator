"""Opt into CPU and GPU integration tests independently."""

import os

import pytest


def pytest_collection_modifyitems(items: list[pytest.Item]) -> None:
    for item in items:
        for marker in ("cpu", "gpu"):
            variable = f"BRICS_RUN_{marker.upper()}_TESTS"
            if item.get_closest_marker(marker) and os.environ.get(variable) != "1":
                item.add_marker(
                    pytest.mark.skip(
                        reason=f"Set {variable}=1 in a configured simulation environment. "
                        "GPU container checks: ./scripts/test-gpu."
                    )
                )


@pytest.fixture(
    params=[
        pytest.param("cpu", marks=pytest.mark.cpu, id="cpu"),
        pytest.param("cuda:0", marks=pytest.mark.gpu, id="gpu"),
    ]
)
def simulation_device(request: pytest.FixtureRequest) -> str:
    """Run the same reference on each explicitly enabled execution device."""
    return request.param
