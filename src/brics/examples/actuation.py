"""Bounded jointed support with one native velocity servo and a unilateral tendon.

The procedural masses, geometry and servo law are declared in the actuation guide.
Configuration and samples need no optional engine. Native objects stay scene-owned.
"""

import re
from dataclasses import dataclass
from math import isfinite

from brics._validation import _real_float


@dataclass(frozen=True, slots=True)
class VelocityCommand:
    """A held world-Z support velocity request at an absolute physics boundary.

    Attributes:
        step_index: Non-negative integer interval-start index, excluding booleans.
            The command is first applied during the step starting at this index.
        velocity_z_world_m_s: Finite requested velocity in m/s, positive upwards.
            Requests outside +/-0.05 m/s are valid and saturate before transfer;
            they are neither observed motion nor a physical speed guarantee.
    """

    step_index: int
    velocity_z_world_m_s: float

    def __post_init__(self) -> None:
        if isinstance(self.step_index, bool) or not isinstance(self.step_index, int):
            raise TypeError("step_index must be an integer")
        if self.step_index < 0:
            raise ValueError("step_index must be non-negative")
        value = _real_float(self.velocity_z_world_m_s, "velocity_z_world_m_s")
        if not isfinite(value):
            raise ValueError("velocity_z_world_m_s must be finite")
        object.__setattr__(self, "velocity_z_world_m_s", value)


@dataclass(frozen=True, slots=True)
class ActuationConfig:
    """Immutable episode inputs for the bounded, contact-free servo reference.

    World +Z is up. A 1 kg support slides along world Z through the origin, with
    native soft travel limits +/-0.1 m. A 1 kg free payload hangs from its COM on
    the nominal 1 m upper-limit tendon. Both inertias are diagonal .004 kg m².
    Gravity is -9.81 m/s². Initial support position/velocity are zero; payload
    radius is 1.0004 m, with identity orientation and zero initial velocities.
    No warm-up is performed. The native servo is F=19.62+100*(u-v) N, clipped
    at the configured effort. It has no position feedback, activation or delay.
    The guide distinguishes these declared model choices from calibration.

    Attributes:
        commands: Copied tuple of VelocityCommand events in strictly increasing
            order, each before steps. Empty means hold zero throughout. Before
            the first event the request is zero; the final request remains held.
            There is no interpolation, target integration or slew limiter.
        initial_angle_rad: Release angle from downward vertical towards +X,
            within +/-0.05 rad. Non-zero swing has its own motion references.
        effort_limit_n: Native symmetric actuator-force limit, 22 through 25 N.
            Saturation can prevent tracking; this is not a total reaction limit.
        time_step_s: Exactly 0.001 or 0.002 s; no timing is silently rounded.
        steps: Non-negative integer count, excluding booleans, at most 6 s total.
        device: Explicit cpu or cuda:N; unavailable devices fail without fallback.

    Raises:
        TypeError: For malformed commands, steps or non-real physical scalars.
        ValueError: For non-finite or unsupported inputs, duplicate/out-of-order
            events or events with no interval left in the original episode.
    """

    commands: tuple[VelocityCommand, ...] = ()
    initial_angle_rad: float = 0.0
    effort_limit_n: float = 25.0
    time_step_s: float = 0.002
    steps: int = 2500
    device: str = "cuda:0"

    def __post_init__(self) -> None:
        for name, lower, upper in (
            ("initial_angle_rad", -0.05, 0.05),
            ("effort_limit_n", 22.0, 25.0),
        ):
            value = _real_float(getattr(self, name), name)
            object.__setattr__(self, name, value)
            if not isfinite(value) or not lower <= value <= upper:
                raise ValueError(f"{name} must be finite and in [{lower}, {upper}]")
        dt = _real_float(self.time_step_s, "time_step_s")
        object.__setattr__(self, "time_step_s", dt)
        if dt not in (0.001, 0.002):
            raise ValueError("time_step_s must be exactly 0.001 or 0.002 s")
        if isinstance(self.steps, bool) or not isinstance(self.steps, int):
            raise TypeError("steps must be an integer")
        if not 0 <= self.steps <= 6.0 / dt:
            raise ValueError("steps must be non-negative with duration at most 6 s")
        if not isinstance(self.device, str) or not re.fullmatch(
            r"cpu|cuda:[0-9]+", self.device
        ):
            raise ValueError("device must be 'cpu' or explicit 'cuda:N'")
        commands = tuple(self.commands)
        previous = -1
        for command in commands:
            if not isinstance(command, VelocityCommand):
                raise TypeError("commands must contain VelocityCommand values")
            if not previous < command.step_index < self.steps:
                raise ValueError("schedule steps must increase and precede episode end")
            previous = command.step_index
        object.__setattr__(self, "commands", commands)
