"""Installed command-line interface for the BRICS reference experiments."""

import argparse
import sys
from pathlib import Path

from brics.examples.free_fall import FreeFallConfig, SimulationError
from brics.recording import record_free_fall


def main(argv: list[str] | None = None) -> int:
    """Run a BRICS command and report its outcome.

    Unexpected backend exceptions retain their traceback. Merely requesting help
    never loads Newton.

    Args:
        argv: Command-line tokens, excluding the executable name. If None,
            argparse reads sys.argv[1:].

    Returns:
        Zero after a completed run, or one after an expected runtime or output
        error has been reported on stderr.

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
    args = parser.parse_args(argv)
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
        free_fall.error(str(error))

    try:
        record_free_fall(config, args.output_dir)
    except (SimulationError, OSError) as error:
        print(f"brics: error: {error}", file=sys.stderr)
        return 1
    print(f"Saved trajectory and run record to {args.output_dir}")
    return 0
