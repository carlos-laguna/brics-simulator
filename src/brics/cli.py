"""Installed command-line interface for the BRICS reference experiments."""

import argparse
import sys
from pathlib import Path

from brics.determinism import DeterminismProbeConfig
from brics.examples.free_fall import FreeFallConfig, SimulationError
from brics.recording import record_determinism_probe, record_free_fall


def main(argv: list[str] | None = None) -> int:
    """Run a BRICS command and report its outcome.

    Unexpected backend exceptions retain their traceback. Merely requesting help
    never loads Newton.

    Args:
        argv: Command-line tokens, excluding the executable name. If None,
            argparse reads sys.argv[1:].

    Returns:
        Zero after a completed run or a passed probe, or one after an expected
        runtime or output error, or a failed determinism probe, has been
        reported on stderr.

    Raises:
        SystemExit: With code zero for help or two for invalid arguments.
    """
    parser = argparse.ArgumentParser(
        prog="brics", description="BRICS reference experiments"
    )
    commands = parser.add_subparsers(dest="command", required=True)
    free_fall = commands.add_parser("free-fall", help="Record a headless free-fall run")
    defaults = FreeFallConfig()
    free_fall.add_argument(
        "--initial-height-m", type=float, default=defaults.initial_height_m
    )
    free_fall.add_argument(
        "--initial-velocity-z-m-s", type=float, default=defaults.initial_velocity_z_m_s
    )
    free_fall.add_argument(
        "--gravity-z-m-s2", type=float, default=defaults.gravity_z_m_s2
    )
    free_fall.add_argument("--time-step-s", type=float, default=defaults.time_step_s)
    free_fall.add_argument("--steps", type=int, default=defaults.steps)
    free_fall.add_argument(
        "--device",
        default=defaults.device,
        help="cpu or an explicit CUDA device (default: cuda:0)",
    )
    free_fall.add_argument(
        "--output-dir",
        type=Path,
        required=True,
        help="New directory for trajectory.csv and run.json",
    )

    determinism = commands.add_parser(
        "determinism",
        help="Run and record the replay/restore determinism probe (free fall)",
    )
    probe_defaults = DeterminismProbeConfig()
    determinism.add_argument(
        "--time-step-s", type=float, default=probe_defaults.time_step_s
    )
    determinism.add_argument("--steps", type=int, default=probe_defaults.steps)
    determinism.add_argument(
        "--snapshot-step",
        type=int,
        default=probe_defaults.snapshot_step,
        help="Step at which the restore check captures state (default: 20)",
    )
    determinism.add_argument(
        "--tolerance",
        type=float,
        default=probe_defaults.tolerance,
        help="Accepted worst-case difference per quantity in SI units (default: 0)",
    )
    determinism.add_argument(
        "--device",
        default=probe_defaults.device,
        help="cpu or an explicit CUDA device (default: cuda:0)",
    )
    determinism.add_argument(
        "--output-dir",
        type=Path,
        required=True,
        help="New directory for probe.json",
    )

    args = parser.parse_args(argv)
    if args.command == "determinism":
        return _run_determinism(determinism, args)
    return _run_free_fall(free_fall, args)


def _run_free_fall(parser: argparse.ArgumentParser, args: argparse.Namespace) -> int:
    try:
        config = FreeFallConfig(
            initial_height_m=args.initial_height_m,
            initial_velocity_z_m_s=args.initial_velocity_z_m_s,
            gravity_z_m_s2=args.gravity_z_m_s2,
            time_step_s=args.time_step_s,
            steps=args.steps,
            device=args.device,
        )
    except (TypeError, ValueError) as error:
        parser.error(str(error))

    try:
        record_free_fall(config, args.output_dir)
    except (SimulationError, OSError) as error:
        print(f"brics: error: {error}", file=sys.stderr)
        return 1
    print(f"Saved trajectory and run record to {args.output_dir}")
    return 0


def _run_determinism(parser: argparse.ArgumentParser, args: argparse.Namespace) -> int:
    try:
        config = DeterminismProbeConfig(
            time_step_s=args.time_step_s,
            steps=args.steps,
            snapshot_step=args.snapshot_step,
            tolerance=args.tolerance,
            device=args.device,
        )
    except (TypeError, ValueError) as error:
        parser.error(str(error))

    try:
        report = record_determinism_probe(config, args.output_dir)
    except (SimulationError, OSError) as error:
        print(f"brics: error: {error}", file=sys.stderr)
        return 1
    if not report.passed:
        print(
            "brics: determinism probe failed: worst-case differences exceed "
            f"the tolerance. See {args.output_dir / 'probe.json'}.",
            file=sys.stderr,
        )
        return 1
    print(f"Determinism probe passed. Saved probe record to {args.output_dir}")
    return 0
