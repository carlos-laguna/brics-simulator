"""Compare real build artifacts with the checkout when BRICS_DIST_DIR is set.

These checks guard the current code-only distribution boundary. Add intended data
files explicitly when a supported scene needs packaged assets.
"""

import os
import re
import stat
import tarfile
import tomllib
import zipfile
from collections import Counter
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(
    "BRICS_DIST_DIR" not in os.environ, reason="Built-distribution check only"
)

_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def distribution_name() -> str:
    """Identify the expected release independently of the supplied filenames."""
    with (_ROOT / "pyproject.toml").open("rb") as stream:
        project = tomllib.load(stream)["project"]
    return f"{project['name']}-{project['version']}"


def _artifact(pattern: str) -> Path:
    directory = Path(os.environ["BRICS_DIST_DIR"]).resolve()
    matches = list(directory.glob(pattern))
    assert len(matches) == 1, f"Expected one {pattern} in {directory}, found {matches}"
    (path,) = matches
    assert path.is_file(), path
    return path


@pytest.fixture
def source_archive(distribution_name: str) -> Path:
    """Select one source archive for both the inventory and README checks."""
    source = _artifact("*.tar.gz")
    assert source.name == f"{distribution_name}.tar.gz"
    return source


@pytest.fixture
def runtime_files() -> dict[str, Path]:
    """Find the build inputs in this checkout, including local edits."""
    source = _ROOT / "src"
    package = source / "brics"
    files = {
        path.relative_to(source).as_posix(): path
        for path in package.rglob("*.py")
        if path.is_file() and "__pycache__" not in path.relative_to(package).parts
    }
    assert "brics/cli.py" in files
    files["brics/py.typed"] = package / "py.typed"
    return files


def _check_inventory(names: list[str], expected: set[str]) -> None:
    for name, count in Counter(names).items():
        assert count == 1, f"Duplicate archive member {name}"
    assert set(names) == expected


def test_wheel_contains_only_runtime_code_types_and_metadata(
    distribution_name: str, runtime_files: dict[str, Path]
) -> None:
    wheel = _artifact("*.whl")
    assert wheel.name.startswith(f"{distribution_name}-")
    metadata = {"METADATA", "WHEEL", "RECORD", "entry_points.txt", "licenses/LICENSE"}
    expected = {f"{distribution_name}.dist-info/{name}" for name in metadata}
    with zipfile.ZipFile(wheel) as archive:
        files = [item for item in archive.infolist() if not item.is_dir()]
        _check_inventory(
            [item.filename for item in files], expected | runtime_files.keys()
        )
        for item in files:
            # ZIP entries may omit Unix file type bits.
            name = item.filename
            assert stat.S_IFMT(item.external_attr >> 16) in (0, stat.S_IFREG), name
            if name in runtime_files:
                assert archive.read(item) == runtime_files[name].read_bytes(), name


def test_source_archive_contains_only_build_inputs(
    source_archive: Path, distribution_name: str, runtime_files: dict[str, Path]
) -> None:
    runtime = {
        f"{distribution_name}/src/{name}": path for name, path in runtime_files.items()
    }
    inputs = {"PKG-INFO", "pyproject.toml", "README.md", "LICENSE"}
    with tarfile.open(source_archive) as archive:
        files = [item for item in archive.getmembers() if not item.isdir()]
        names = [item.name for item in files]
        # The backend can retain the original when it normalises pyproject.toml.
        if f"{distribution_name}/pyproject.toml.orig" in names:
            inputs.add("pyproject.toml.orig")
        expected = {f"{distribution_name}/{name}" for name in inputs}
        _check_inventory(names, expected | runtime.keys())
        for item in files:
            assert item.isfile(), item.name
            if item.name in runtime:
                stream = archive.extractfile(item)
                assert stream is not None
                assert stream.read() == runtime[item.name].read_bytes(), item.name


def test_distributed_readme_links_work_outside_the_checkout(
    source_archive: Path, distribution_name: str
) -> None:
    with tarfile.open(source_archive) as archive:
        stream = archive.extractfile(f"{distribution_name}/README.md")
        assert stream is not None
        readme = stream.read().decode("utf-8")
    links = re.findall(r"\]\(([^)]+)\)", readme)
    assert links
    assert all(link.startswith(("https://", "#")) for link in links), links
