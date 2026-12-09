"""Checks enabled by scripts/check_wheel.py in an isolated wheel environment."""

import json
import os
import subprocess
import sysconfig
from importlib.metadata import requires, version
from importlib.util import find_spec
from pathlib import Path

import pytest
from packaging.requirements import Requirement

import brics
import brics.cli
import brics.examples.free_fall
import brics.recording

pytestmark = pytest.mark.skipif(
    os.environ.get("BRICS_EXPECT_INSTALLED") != "1", reason="Installed-wheel check only"
)


def test_modules_are_loaded_from_installed_wheel() -> None:
    installed = Path(sysconfig.get_path("purelib")).resolve()
    for module in (brics, brics.cli, brics.examples.free_fall, brics.recording):
        assert Path(module.__file__).resolve().is_relative_to(installed)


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


def test_installed_console_script_works_without_source(tmp_path: Path) -> None:
    command = str(Path(sysconfig.get_path("scripts")) / "brics")
    result = subprocess.run(
        [command, "free-fall", "--help"],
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
            [command, "free-fall", "--output-dir", str(output)],
            cwd=tmp_path,
            check=False,
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert result.returncode == 1
        assert "brics[newton]" in result.stderr
        assert json.loads((output / "run.json").read_text())["status"] == "failed"
