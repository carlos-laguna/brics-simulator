"""Build and check a wheel outside the checkout, optionally running real physics.

Use --inherit-engine only inside the pinned Isaac image: its engine and pytest
remain untouched, while BRICS is installed into a fresh virtual environment.
Native checks install locked dependencies and the wheel into a clean environment.
"""

import argparse
import os
import shutil
import subprocess
import sys
import sysconfig
import tempfile
import venv
from pathlib import Path


def main() -> None:
    """Run the installed package checks; a failed subprocess fails the launcher."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wheel", type=Path)
    parser.add_argument("--device", choices=["cpu", "cuda:0"])
    parser.add_argument("--inherit-engine", action="store_true")
    parser.add_argument(
        "--run", nargs=argparse.REMAINDER, help="Run the image's installed CLI"
    )
    args = parser.parse_args()
    if args.inherit_engine and (
        args.wheel is None or (args.device is None and args.run is None)
    ):
        parser.error("--inherit-engine requires --wheel and either --device or --run")
    if args.run is not None and not args.inherit_engine:
        parser.error("--run requires --inherit-engine")
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix="brics-wheel-") as directory:
        work = Path(directory)
        wheel = args.wheel.resolve() if args.wheel else None
        if wheel is None:
            subprocess.run(
                ["uv", "build", "--wheel", "--out-dir", str(work / "dist")],
                cwd=root,
                check=True,
            )
            (wheel,) = (work / "dist").glob("*.whl")
        if not wheel.is_file():
            parser.error(f"Wheel does not exist: {wheel}")
        environment = work / "environment"
        # The pinned Isaac image has pip but no ensurepip, so the child venv
        # cannot bootstrap its own pip. Create it bare and install from the
        # launching interpreter's pip or uv targeting the child instead.
        venv.EnvBuilder(with_pip=False).create(environment)
        python = environment / "bin" / "python"
        if args.inherit_engine:
            # A child venv's --system-site-packages would miss packages installed
            # in a parent venv. Inherit only the image interpreter's package dirs,
            # never its source PYTHONPATH. The child's own wheel takes precedence.
            site = Path(
                sysconfig.get_path(
                    "purelib",
                    vars={"base": str(environment), "platbase": str(environment)},
                )
            )
            parent_sites = sorted(
                {sysconfig.get_path("purelib"), sysconfig.get_path("platlib")}
            )
            (site / "brics-image-environment.pth").write_text(
                "\n".join(parent_sites) + "\n", encoding="utf-8"
            )
            subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "pip",
                    "--python",
                    str(python),
                    "--disable-pip-version-check",
                    "install",
                    "--no-deps",
                    str(wheel),
                ],
                cwd=work,
                check=True,
            )
        else:
            requirements = work / "requirements.txt"
            export = [
                "uv",
                "export",
                "--locked",
                "--group",
                "dev",
                "--no-emit-project",
                "--no-hashes",
                "--output-file",
                str(requirements),
            ]
            if args.device:
                export.extend(["--extra", "newton"])
            subprocess.run(export, cwd=root, check=True, stdout=subprocess.DEVNULL)
            specification = str(wheel) + ("[newton]" if args.device else "")
            subprocess.run(
                [
                    "uv",
                    "pip",
                    "install",
                    "--python",
                    str(python),
                    "--requirement",
                    str(requirements),
                    specification,
                ],
                cwd=work,
                check=True,
            )
        process_environment = os.environ.copy()
        for key in (
            "PYTHONPATH",
            "PYTHONHOME",
            "BRICS_RUN_CPU_TESTS",
            "BRICS_RUN_GPU_TESTS",
            "BRICS_DIST_DIR",
        ):
            process_environment.pop(key, None)
        if args.run is not None:
            result = subprocess.run(
                [str(environment / "bin" / "brics"), *args.run],
                cwd=root / "outputs",
                env=process_environment,
                check=False,
            )
            raise SystemExit(result.returncode)
        shutil.copytree(
            root / "tests", work / "tests", ignore=shutil.ignore_patterns("__pycache__")
        )
        shutil.copy2(root / "pyproject.toml", work / "pyproject.toml")
        process_environment.update(
            {
                "BRICS_EXPECT_INSTALLED": "1",
                "BRICS_EXPECT_ENGINE": "1" if args.device else "0",
                "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1",
                "PYTEST_ADDOPTS": "-p no:cacheprovider",
            }
        )
        if args.device:
            marker = "CPU" if args.device == "cpu" else "GPU"
            process_environment[f"BRICS_RUN_{marker}_TESTS"] = "1"
        subprocess.run(
            [
                str(python),
                "-I",
                "-m",
                "pytest",
                "--import-mode=importlib",
                "-v",
                "tests",
            ],
            cwd=work,
            env=process_environment,
            check=True,
        )


if __name__ == "__main__":
    main()
