"""Inspect real build artifacts when BRICS_DIST_DIR names a build directory.

These checks guard the current code-only distribution boundary. Add intended data
files explicitly when a supported scene needs packaged assets.
"""

import os
import re
import tarfile
import zipfile
from pathlib import Path, PurePosixPath

import pytest

pytestmark = pytest.mark.skipif(
    "BRICS_DIST_DIR" not in os.environ, reason="Built-distribution check only"
)


@pytest.fixture
def distribution_dir() -> Path:
    """Return the explicitly requested directory; missing artifacts must fail."""
    return Path(os.environ["BRICS_DIST_DIR"]).resolve()


def test_wheel_contains_only_runtime_code_types_and_metadata(
    distribution_dir: Path,
) -> None:
    (wheel,) = distribution_dir.glob("brics-*.whl")
    with zipfile.ZipFile(wheel) as archive:
        names = [item.filename for item in archive.infolist() if not item.is_dir()]
    assert "brics/cli.py" in names
    assert "brics/py.typed" in names
    for name in names:
        path = PurePosixPath(name)
        assert not path.is_absolute() and ".." not in path.parts, name
        if path.parts[0] == "brics":
            assert path.suffix == ".py" or name == "brics/py.typed", name
        else:
            assert path.parts[0].endswith(".dist-info"), name
            assert "/".join(path.parts[1:]) in {
                "METADATA",
                "WHEEL",
                "RECORD",
                "entry_points.txt",
                "licenses/LICENSE",
            }, name
    assert any(name.endswith(".dist-info/licenses/LICENSE") for name in names)


def test_source_archive_contains_only_build_inputs(distribution_dir: Path) -> None:
    (source,) = distribution_dir.glob("brics-*.tar.gz")
    with tarfile.open(source) as archive:
        files = [item for item in archive.getmembers() if not item.isdir()]
    names = set()
    for item in files:
        path = PurePosixPath(item.name)
        assert item.isfile(), item.name
        assert not path.is_absolute() and ".." not in path.parts, item.name
        relative = path.relative_to(source.name.removesuffix(".tar.gz"))
        names.add(str(relative))
        if relative.parts[:2] == ("src", "brics"):
            assert relative.suffix == ".py" or str(relative) == "src/brics/py.typed"
        else:
            assert str(relative) in {
                "PKG-INFO",
                "pyproject.toml",
                "pyproject.toml.orig",
                "README.md",
                "LICENSE",
            }, item.name
    assert {"pyproject.toml", "README.md", "LICENSE", "src/brics/py.typed"} <= names


def test_distributed_readme_links_work_outside_the_checkout(
    distribution_dir: Path,
) -> None:
    (source,) = distribution_dir.glob("brics-*.tar.gz")
    with tarfile.open(source) as archive:
        stream = archive.extractfile(f"{source.name.removesuffix('.tar.gz')}/README.md")
        assert stream is not None
        readme = stream.read().decode("utf-8")
    links = re.findall(r"\]\(([^)]+)\)", readme)
    assert links
    assert all(link.startswith(("https://", "#")) for link in links), links
