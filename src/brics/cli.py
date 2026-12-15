"""Installed command-line interface for the BRICS reference experiments."""

import argparse
import sys
from dataclasses import replace
from pathlib import Path

from brics.actuation_probe import ActuationProbeConfig
from brics.contact_probe import ContactProbeConfig, ContactProbeReport
from brics.determinism import DeterminismProbeConfig
from brics.examples.actuation import ActuationConfig, VelocityCommand
from brics.examples.contact import contact_reference
from brics.examples.free_fall import FreeFallConfig, SimulationError
from brics.examples.pendulum import PendulumConfig
from brics.examples.safety import _is_invalid_measurement, safety_reference
from brics.examples.wind import RectangularGust, WindConfig
from brics.pendulum_probe import PendulumProbeConfig
from brics.recording import (
    record_actuation,
    record_actuation_probe,
    record_contact,
    record_contact_probe,
    record_determinism_probe,
    record_free_fall,
    record_pendulum,
    record_pendulum_probe,
    record_safety,
    record_safety_probe,
    record_wind,
    record_wind_probe,
)
from brics.safety_probe import SafetyProbeConfig, SafetyProbeReport
from brics.wind_probe import WindProbeConfig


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
        help="Record replay/restore checks for physical references and safety S0",
    )
    probe_defaults = DeterminismProbeConfig()
    determinism.add_argument(
        "--scene",
        choices=("free-fall", "pendulum", "actuation", "wind", "contact", "safety"),
        default="free-fall",
    )
    determinism.add_argument(
        "--time-step-s",
        type=float,
        help="Physics step: free fall 0.01 s; suspension scenes 0.002 s",
    )
    determinism.add_argument(
        "--steps",
        type=int,
        help="Original episode steps: free fall 40; pendulum 3000; actuation/wind 2500",
    )
    determinism.add_argument(
        "--snapshot-step",
        type=int,
        help="Absolute capture step: free fall 20; suspension half of steps (zero supported)",
    )
    determinism.add_argument(
        "--tolerance",
        type=float,
        default=probe_defaults.tolerance,
        help="Legacy free-fall tolerance in SI units; suspension scenes require zero",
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
    determinism.add_argument(
        "--destination",
        choices=("fresh", "divergent"),
        default="fresh",
        help="Suspension restore destination; divergent runs a declared test-only history",
    )
    for name in (
        "nominal-length-m",
        "mass-kg",
        "initial-angle-rad",
        "gravity-z-m-s2",
        "initial-extension-m",
        "initial-radial-velocity-m-s",
    ):
        determinism.add_argument(
            f"--{name}",
            type=float,
            help="Pendulum scene input; see brics pendulum --help",
        )

    pendulum = commands.add_parser(
        "pendulum", help="Record a fixed-anchor suspension reference"
    )
    pendulum_defaults = PendulumConfig()
    pendulum.add_argument(
        "--nominal-length-m", type=float, default=pendulum_defaults.nominal_length_m
    )
    pendulum.add_argument("--mass-kg", type=float, default=pendulum_defaults.mass_kg)
    pendulum.add_argument(
        "--initial-angle-rad", type=float, default=pendulum_defaults.initial_angle_rad
    )
    pendulum.add_argument(
        "--initial-extension-m",
        type=float,
        default=pendulum_defaults.initial_extension_m,
        help="Initial radius minus nominal length, m; negative is slack",
    )
    pendulum.add_argument(
        "--initial-radial-velocity-m-s",
        type=float,
        default=pendulum_defaults.initial_radial_velocity_m_s,
        help="Initial outward COM speed, m/s; transition inputs need 0.25--0.5 ms steps and <=0.2 s",
    )
    pendulum.add_argument(
        "--gravity-z-m-s2", type=float, default=pendulum_defaults.gravity_z_m_s2
    )
    pendulum.add_argument(
        "--time-step-s", type=float, default=pendulum_defaults.time_step_s
    )
    pendulum.add_argument("--steps", type=int, default=pendulum_defaults.steps)
    pendulum.add_argument(
        "--device",
        default=pendulum_defaults.device,
        help="cpu or explicit cuda:N (default: cuda:0)",
    )
    pendulum.add_argument(
        "--output-dir",
        type=Path,
        required=True,
        help="New directory for trajectory.csv and run.json",
    )

    actuation = commands.add_parser(
        "actuation", help="Record the bounded jointed velocity servo"
    )
    for name in ("time-step-s", "initial-angle-rad"):
        actuation.add_argument(f"--{name}", type=float)
    actuation.add_argument("--steps", type=int)
    actuation.add_argument("--device", default="cuda:0")
    actuation.add_argument("--output-dir", type=Path, required=True)
    wind = commands.add_parser(
        "wind", help="Record a bounded prescribed payload COM load"
    )
    for name in ("time-step-s", "initial-angle-rad"):
        wind.add_argument(f"--{name}", type=float)
    wind.add_argument("--steps", type=int)
    wind.add_argument("--device", default="cuda:0")
    wind.add_argument("--output-dir", type=Path, required=True)
    contact = commands.add_parser(
        "contact", help="Record a bounded receiving-tray reference"
    )
    contact.add_argument("--time-step-s", type=float)
    contact.add_argument("--steps", type=int)
    contact.add_argument("--device", default="cuda:0")
    contact.add_argument("--output-dir", type=Path, required=True)
    safety = commands.add_parser(
        "safety", help="Record bounded measurement-only safety S0"
    )
    safety.add_argument("--time-step-s", type=float)
    safety.add_argument("--steps", type=int)
    safety.add_argument("--device", default="cuda:0")
    safety.add_argument("--output-dir", type=Path, required=True)
    for selected in (contact, determinism, safety):
        selected.add_argument(
            "--reference",
            choices=("seat", "rim", "release")
            if selected is contact
            else ("seat", "rim", "release", "zone", "overspeed", "hold"),
            help="Declared contact/S0 reference (default seat); no hidden warm-up",
        )
    for selected in (wind, determinism, contact):
        selected.add_argument(
            "--force-x-world-n",
            type=float,
            help="Signed payload baseline in N, +/-0.2; wind defaults to 0.2, contact to zero",
        )
        selected.add_argument(
            "--gust-start-step",
            type=int,
            help="Absolute integer pulse onset; supply all three gust flags",
        )
        selected.add_argument(
            "--gust-duration-steps",
            type=int,
            help="Positive pulse duration; end must fit original episode",
        )
        selected.add_argument(
            "--gust-increment-x-world-n",
            type=float,
            help="Additive signed pulse in N; increment and total each +/-0.2",
        )
    for selected in (actuation, determinism, wind):
        selected.add_argument(
            "--sequence",
            choices=("hold", "motion", "lower-limit", "upper-limit"),
            help="Servo reference sequence; default motion for actuation, hold for wind; cut at episode end",
        )
        selected.add_argument(
            "--effort-limit-n",
            type=float,
            help="Actuation native effort limit, 22--25 N (default 25)",
        )

    args = parser.parse_args(argv)
    if args.command == "safety":
        return _run_safety(safety, args, probe=False)
    if args.command == "contact":
        return _run_contact(contact, args, probe=False)
    if args.command == "wind":
        return _run_wind(wind, args, probe=False)
    if args.command == "actuation":
        return _run_actuation(actuation, args, probe=False)
    if args.command == "pendulum":
        return _run_pendulum(pendulum, args)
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
    if args.scene == "safety":
        return _run_safety(parser, args, probe=True)
    if args.scene == "contact":
        return _run_contact(parser, args, probe=True)
    if args.reference is not None:
        parser.error("--reference requires --scene contact")
    if args.scene == "wind":
        return _run_wind(parser, args, probe=True)
    if any(
        getattr(args, name) is not None
        for name in (
            "force_x_world_n",
            "gust_start_step",
            "gust_duration_steps",
            "gust_increment_x_world_n",
        )
    ):
        parser.error("Wind inputs require --scene wind")
    if args.scene == "actuation":
        return _run_actuation(parser, args, probe=True)
    if args.sequence is not None or args.effort_limit_n is not None:
        parser.error("Servo sequence and effort limit require --scene actuation")
    if args.scene == "pendulum":
        return _run_pendulum_probe(parser, args)
    physical_names = (
        "nominal_length_m",
        "mass_kg",
        "initial_angle_rad",
        "gravity_z_m_s2",
        "initial_extension_m",
        "initial_radial_velocity_m_s",
    )
    if args.destination != "fresh" or any(
        getattr(args, name) is not None for name in physical_names
    ):
        parser.error(
            "Suspension inputs and divergent destinations require --scene pendulum"
        )
    defaults = DeterminismProbeConfig()
    try:
        config = DeterminismProbeConfig(
            time_step_s=defaults.time_step_s
            if args.time_step_s is None
            else args.time_step_s,
            steps=defaults.steps if args.steps is None else args.steps,
            snapshot_step=defaults.snapshot_step
            if args.snapshot_step is None
            else args.snapshot_step,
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


def _run_pendulum_probe(
    parser: argparse.ArgumentParser, args: argparse.Namespace
) -> int:
    if args.tolerance != 0:
        parser.error(
            "Pendulum comparisons require exact equality: --tolerance must be zero"
        )
    try:
        values = {
            name: getattr(args, name)
            for name in (
                "nominal_length_m",
                "mass_kg",
                "initial_angle_rad",
                "gravity_z_m_s2",
                "initial_extension_m",
                "initial_radial_velocity_m_s",
                "time_step_s",
                "steps",
                "device",
            )
            if getattr(args, name) is not None
        }
        scene = PendulumConfig(**values)
        snapshot = (
            scene.steps // 2 if args.snapshot_step is None else args.snapshot_step
        )
        config = PendulumProbeConfig(scene, snapshot, args.destination)
    except (TypeError, ValueError) as error:
        parser.error(str(error))
    try:
        report = record_pendulum_probe(config, args.output_dir)
    except (SimulationError, OSError, ValueError) as error:
        print(f"brics: error: {error}", file=sys.stderr)
        return 1
    if not report.passed:
        print(
            f"brics: determinism probe failed. See {args.output_dir / 'probe.json'}.",
            file=sys.stderr,
        )
        return 1
    print(f"Determinism probe passed. Saved probe record to {args.output_dir}")
    return 0


def _run_pendulum(parser: argparse.ArgumentParser, args: argparse.Namespace) -> int:
    try:
        config = PendulumConfig(
            nominal_length_m=args.nominal_length_m,
            mass_kg=args.mass_kg,
            initial_angle_rad=args.initial_angle_rad,
            initial_extension_m=args.initial_extension_m,
            initial_radial_velocity_m_s=args.initial_radial_velocity_m_s,
            gravity_z_m_s2=args.gravity_z_m_s2,
            time_step_s=args.time_step_s,
            steps=args.steps,
            device=args.device,
        )
    except (TypeError, ValueError) as error:
        parser.error(str(error))
    try:
        record_pendulum(config, args.output_dir)
    except (SimulationError, OSError) as error:
        print(f"brics: error: {error}", file=sys.stderr)
        return 1
    print(f"Saved trajectory and run record to {args.output_dir}")
    return 0


def _run_actuation(
    parser: argparse.ArgumentParser, args: argparse.Namespace, *, probe: bool
) -> int:
    if probe:
        if args.tolerance != 0:
            parser.error(
                "Actuation comparisons require exact equality: --tolerance must be zero"
            )
        if any(
            getattr(args, name) is not None
            for name in (
                "mass_kg",
                "nominal_length_m",
                "gravity_z_m_s2",
                "initial_extension_m",
                "initial_radial_velocity_m_s",
            )
        ):
            parser.error(
                "Actuation uses fixed masses, gravity and initial line geometry"
            )
    try:
        scene = _servo_config(args)
        if probe:
            snapshot = (
                scene.steps // 2 if args.snapshot_step is None else args.snapshot_step
            )
            config = ActuationProbeConfig(scene, snapshot, args.destination)
    except (TypeError, ValueError) as error:
        parser.error(str(error))
    try:
        if probe:
            report = record_actuation_probe(config, args.output_dir)
            if not report.passed:
                print(
                    f"brics: actuation probe differed. See {args.output_dir / 'probe.json'}.",
                    file=sys.stderr,
                )
                return 1
        else:
            record_actuation(scene, args.output_dir)
    except (SimulationError, OSError, ValueError) as error:
        print(f"brics: error: {error}", file=sys.stderr)
        return 1
    print(f"Saved actuation {'probe' if probe else 'run'} record to {args.output_dir}")
    return 0


def _servo_config(
    args: argparse.Namespace, default_sequence: str = "motion"
) -> ActuationConfig:
    """Build the two jointed CLI scenes from the same small reference sequences."""
    dt = 0.002 if args.time_step_s is None else args.time_step_s
    # Validate timing before deriving any integer reference event boundary.
    base = ActuationConfig(time_step_s=dt, steps=0)
    steps = int(5 / base.time_step_s) if args.steps is None else args.steps
    sequence = args.sequence or default_sequence
    if sequence == "hold":
        events: tuple[tuple[float, float], ...] = ()
    elif sequence == "motion":
        events = ((0.5, -0.05), (2.0, 0.0), (2.5, 0.05), (4.0, 0.0))
    else:
        sign = -1 if sequence == "lower-limit" else 1
        events = ((0.0, sign * 0.08), (3.0, -sign * 0.05), (3.75, 0.0))
    commands = tuple(
        VelocityCommand(int(time / dt), speed)
        for time, speed in events
        if time / dt < steps
    )
    return ActuationConfig(
        commands=commands,
        initial_angle_rad=0.0
        if args.initial_angle_rad is None
        else args.initial_angle_rad,
        effort_limit_n=25.0 if args.effort_limit_n is None else args.effort_limit_n,
        time_step_s=dt,
        steps=steps,
        device=args.device,
    )


def _run_wind(
    parser: argparse.ArgumentParser, args: argparse.Namespace, *, probe: bool
) -> int:
    if probe:
        if args.tolerance != 0:
            parser.error(
                "Wind comparisons require exact equality: --tolerance must be zero"
            )
        if any(
            getattr(args, name) is not None
            for name in (
                "mass_kg",
                "nominal_length_m",
                "gravity_z_m_s2",
                "initial_extension_m",
                "initial_radial_velocity_m_s",
            )
        ):
            parser.error(
                "Wind uses the fixed actuation masses, gravity and initial geometry"
            )
    try:
        servo = _servo_config(args, default_sequence="hold")
        values = (
            args.gust_start_step,
            args.gust_duration_steps,
            args.gust_increment_x_world_n,
        )
        if any(v is not None for v in values) and any(v is None for v in values):
            raise ValueError("Supply gust start, duration and increment together")
        gust = RectangularGust(*values) if all(v is not None for v in values) else None
        scene = WindConfig(
            servo, 0.2 if args.force_x_world_n is None else args.force_x_world_n, gust
        )
        if probe:
            config = WindProbeConfig(
                scene,
                servo.steps // 2 if args.snapshot_step is None else args.snapshot_step,
                args.destination,
            )
    except (TypeError, ValueError) as error:
        parser.error(str(error))
    try:
        if probe:
            report = record_wind_probe(config, args.output_dir)
            if not report.passed:
                print(
                    f"brics: wind probe differed. See {args.output_dir / 'probe.json'}.",
                    file=sys.stderr,
                )
                return 1
        else:
            record_wind(scene, args.output_dir)
    except (SimulationError, OSError, ValueError) as error:
        print(f"brics: error: {error}", file=sys.stderr)
        return 1
    print(f"Saved wind {'probe' if probe else 'run'} record to {args.output_dir}")
    return 0


def _print_placement_comparisons(
    report: ContactProbeReport | SafetyProbeReport,
) -> None:
    evidence = report.restoration_evidence
    coverage = evidence.physical_divergence.replace("-", " ") if evidence else "unknown"
    print(f"Physical divergence at matched steps was {coverage}.")
    replay = "matched" if report.replay.identical else "differed"
    restore = "matched" if report.restore.identical else "differed"
    suffix = " (cached boundary only)" if report.restore.sample_count == 1 else ""
    print(f"Replay {replay}. Restored continuation {restore}{suffix}.")


def _run_contact(
    parser: argparse.ArgumentParser, args: argparse.Namespace, *, probe: bool
) -> int:
    if probe:
        if args.tolerance != 0:
            parser.error(
                "Contact comparisons require exact equality: --tolerance must be zero"
            )
        if any(
            getattr(args, n) is not None
            for n in (
                "mass_kg",
                "nominal_length_m",
                "gravity_z_m_s2",
                "initial_extension_m",
                "initial_radial_velocity_m_s",
                "initial_angle_rad",
                "sequence",
                "effort_limit_n",
            )
        ):
            parser.error(
                "Contact CLI uses fixed geometry and declared reference servo profiles"
            )
    try:
        scene = contact_reference(
            args.reference or "seat",
            device=args.device,
            time_step_s=0.002 if args.time_step_s is None else args.time_step_s,
            steps=args.steps,
        )
        values = (
            args.gust_start_step,
            args.gust_duration_steps,
            args.gust_increment_x_world_n,
        )
        if any(v is not None for v in values) and any(v is None for v in values):
            raise ValueError("Supply gust start, duration and increment together")
        gust = RectangularGust(*values) if all(v is not None for v in values) else None
        scene = replace(
            scene,
            wind=WindConfig(
                scene.wind.actuation,
                0.0 if args.force_x_world_n is None else args.force_x_world_n,
                gust,
            ),
        )
        if probe:
            config = ContactProbeConfig(
                scene,
                scene.wind.actuation.steps // 2
                if args.snapshot_step is None
                else args.snapshot_step,
                args.destination,
            )
    except (TypeError, ValueError) as error:
        parser.error(str(error))
    try:
        if probe:
            report = record_contact_probe(config, args.output_dir)
            _print_placement_comparisons(report)
            if not report.passed:
                print(
                    f"brics: contact probe differed. See {args.output_dir / 'probe.json'}.",
                    file=sys.stderr,
                )
                return 1
        else:
            record_contact(scene, args.output_dir)
    except (SimulationError, OSError, ValueError) as error:
        print(f"brics: error: {error}", file=sys.stderr)
        return 1
    print(f"Saved contact {'probe' if probe else 'run'} record to {args.output_dir}")
    return 0


def _run_safety(
    parser: argparse.ArgumentParser, args: argparse.Namespace, *, probe: bool
) -> int:
    if probe:
        if args.tolerance != 0:
            parser.error(
                "Safety comparisons require exact equality: --tolerance must be zero"
            )
        if any(
            getattr(args, name) is not None
            for name in (
                "mass_kg",
                "nominal_length_m",
                "gravity_z_m_s2",
                "initial_extension_m",
                "initial_radial_velocity_m_s",
                "initial_angle_rad",
                "sequence",
                "effort_limit_n",
                "force_x_world_n",
                "gust_start_step",
                "gust_duration_steps",
                "gust_increment_x_world_n",
            )
        ):
            parser.error(
                "Safety CLI uses immutable declared reference profiles and geometry"
            )
    try:
        scene = safety_reference(
            args.reference or "seat",
            device=args.device,
            time_step_s=0.002 if args.time_step_s is None else args.time_step_s,
            steps=args.steps,
        )
        if probe:
            config = SafetyProbeConfig(
                scene,
                scene.contact.wind.actuation.steps // 2
                if args.snapshot_step is None
                else args.snapshot_step,
                args.destination,
            )
    except (TypeError, ValueError) as error:
        parser.error(str(error))
    try:
        if probe:
            report = record_safety_probe(config, args.output_dir)
            _print_placement_comparisons(report)
            if not report.passed:
                print(
                    f"brics: safety probe differed. See {args.output_dir / 'probe.json'}.",
                    file=sys.stderr,
                )
                return 1
        else:
            record_safety(scene, args.output_dir)
    except (SimulationError, OSError, ValueError, TypeError) as error:
        if isinstance(error, (ValueError, TypeError)) and not _is_invalid_measurement(
            error
        ):
            raise
        print(f"brics: error: {error}", file=sys.stderr)
        for note in getattr(error, "__notes__", ()):
            print(note, file=sys.stderr)
        return 1
    print(f"Saved safety {'probe' if probe else 'run'} record to {args.output_dir}")
    return 0
