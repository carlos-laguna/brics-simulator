"""Checks enabled by scripts/check_wheel.py in an isolated wheel environment."""

import json
import os
import subprocess
import sysconfig
from importlib.metadata import metadata, requires, version
from importlib.util import find_spec
from pathlib import Path

import pytest
from packaging.requirements import Requirement

import brics
import brics.actuation_probe
import brics.cli
import brics.contact_probe
import brics.examples.actuation
import brics.examples.contact
import brics.examples.free_fall
import brics.examples.pendulum
import brics.examples.safety
import brics.examples.wind
import brics.pendulum_probe
import brics.recording
import brics.safety
import brics.safety_probe
import brics.wind_probe

pytestmark = pytest.mark.skipif(
    os.environ.get("BRICS_EXPECT_INSTALLED") != "1", reason="Installed-wheel check only"
)


def test_modules_are_loaded_from_installed_wheel() -> None:
    installed = Path(sysconfig.get_path("purelib")).resolve()
    for module in (
        brics,
        brics.cli,
        brics.contact_probe,
        brics.examples.contact,
        brics.wind_probe,
        brics.examples.wind,
        brics.actuation_probe,
        brics.examples.actuation,
        brics.examples.free_fall,
        brics.examples.pendulum,
        brics.pendulum_probe,
        brics.recording,
        brics.safety,
        brics.safety_probe,
        brics.examples.safety,
    ):
        assert Path(module.__file__).resolve().is_relative_to(installed)


def test_installed_package_exposes_inline_types() -> None:
    assert (Path(brics.__file__).parent / "py.typed").is_file()


def test_installed_metadata_links_to_project_and_documentation() -> None:
    links = metadata("brics").get_all("Project-URL") or []
    assert "Documentation, https://carlos-laguna.github.io/brics-simulator/" in links
    assert "Repository, https://github.com/carlos-laguna/brics-simulator" in links
    assert "Issues, https://github.com/carlos-laguna/brics-simulator/issues" in links


def test_engine_installation_matches_selected_extra() -> None:
    if os.environ.get("BRICS_EXPECT_ENGINE") == "1":
        for requirement in requires("brics") or []:
            dependency = Requirement(requirement)
            if dependency.marker is None or dependency.marker.evaluate(
                {"extra": "newton"}
            ):
                assert version(dependency.name) in dependency.specifier
    else:
        assert find_spec("newton") is None
        assert find_spec("warp") is None
        assert find_spec("mujoco") is None
        assert find_spec("mujoco_warp") is None


def test_newton_extra_pins_suspension_dependencies() -> None:
    dependencies = [Requirement(item) for item in requires("brics") or []]
    for name, expected in {
        "newton": "1.6.1",
        "warp-lang": "1.17.0",
        "mujoco": "3.12.0",
        "mujoco-warp": "3.12.0",
    }.items():
        matches = [item for item in dependencies if item.name == name]
        assert len(matches) == 1, name
        dependency = matches[0]
        assert str(dependency.specifier) == f"=={expected}"
        assert dependency.marker is not None
        assert dependency.marker.evaluate({"extra": "newton"})
        assert not dependency.marker.evaluate({"extra": ""})


@pytest.mark.parametrize(
    "scenario", ["free-fall", "pendulum", "actuation", "wind", "contact", "safety"]
)
def test_installed_console_script_works_without_source(
    tmp_path: Path, scenario: str
) -> None:
    command = str(Path(sysconfig.get_path("scripts")) / "brics")
    result = subprocess.run(
        [command, scenario, "--help"],
        cwd=tmp_path,
        check=False,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stderr
    assert "--output-dir" in result.stdout
    if os.environ.get("BRICS_EXPECT_ENGINE") != "1":
        output = tmp_path / "missing"
        result = subprocess.run(
            [command, scenario, "--output-dir", str(output)],
            cwd=tmp_path,
            check=False,
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert result.returncode == 1
        assert "brics[newton]" in result.stderr
        assert json.loads((output / "run.json").read_text())["status"] == "failed"
