"""Measure how much of the driven block's weight reaches the fixed seat."""

from dataclasses import dataclass
from itertools import pairwise
from typing import Any

from .motion import Sample, Vec3
from .reactions import Reaction, _check_balance, _poses, _reactions
from .receiver import _inspect, _receiver, _world_vertices
from .travel import Frame, Pair, _commands, _play


@dataclass(frozen=True)
class Contact:
    """One frictionless seat candidate at the input to a completed step.

    Position and unit normal (towards the band) use world XYZ. Negative
    distance means penetration. Speed is relative normal velocity at the
    contact point before response, negative on approach. Force is compressive.
    """

    band: str
    position_m: Vec3
    normal: Vec3
    distance_m: float
    speed_m_s: float
    normal_n: float


@dataclass(frozen=True)
class Trial:
    """Copied frames and minimum band height above the seat plane from reset.

    contacts[i] acts on frames[i] to produce frames[i+1]. The latter
    reports the command, drive force and tension for that same interval.
    line_z_n[i] is the upward line component at that input.
    """

    frames: tuple[Frame, ...]
    gap_m: tuple[float, ...]
    contacts: tuple[tuple[Contact, ...], ...]
    line_z_n: tuple[float, ...]

    @property
    def seat_z_n(self) -> tuple[float, ...]:
        """Return upward seat force on the block for each input interval."""
        return tuple(
            sum(c.normal_n * c.normal[2] for c in rows) for rows in self.contacts
        )

    @property
    def outcome(self) -> str:
        """Classify the measured final half-second without consulting the commands."""
        from math import hypot

        seat = self.seat_z_n
        count = round(0.5 / self.frames[1].block.time_s)
        partial = True
        unloaded = True
        for i in range(len(seat) - count, len(seat)):
            line = self.line_z_n[i]
            end = self.frames[i + 1]
            effort = end.effort_n
            if (
                effort is None
                or abs(line + seat[i] - 117.72) > 0.5
                or abs(effort[1] - line - 117.72) > 0.5
                or abs(end.velocity_m_s[2]) >= 0.00025
                or hypot(*end.velocity_m_s) >= 0.005
                or hypot(*end.block.velocity_m_s) >= 0.005
                or hypot(*end.block.omega_rad_s) >= 0.01
            ):
                return "unsettled"
            loaded = {c.band for c in self.contacts[i] if c.normal_n > 0}
            partial &= (
                loaded == {"Band0", "Band1"}
                and abs(seat[i] - 36) < 1
                and abs(line - 81.72) < 1
                and abs(effort[1] - 199.44) < 1
            )
            unloaded &= seat[i] < 1 and abs(line - 117.72) < 1
        if partial:
            return "partial"
        if unloaded:
            if not any(self.contacts) and min(self.gap_m) > 0.01:
                return "clear"
            if max(seat) > 1:
                return "touch"
        return "unresolved"


def _check_bands(points: tuple[Reaction, ...], centre: Any, rotation: Any) -> None:
    """Require both witnesses on the seat and the identified band."""
    import numpy as np

    for c in points:
        # The native point is midway between the two witnesses. A swapped
        # band preserves both impulses, so check the actual bevelled footprint.
        band = c.solid
        half = np.array(c.normal) * (c.distance_m / 2)
        x_local, y_local, z_local = rotation.T @ (c.position_m + half - centre)
        u, v = abs(x_local), abs(y_local - (-0.27 if band == "Band0" else 0.27))
        if not (
            abs(c.position_m[2] - half[2] - 0.147) <= 1e-5
            and abs(z_local + 0.153) <= 1e-5
            and u <= 0.24301
            and v <= 0.02601
            and u + v <= 0.26401
        ):
            raise ValueError("Contact point outside named surfaces")


def _gaps(local: dict[str, Any], p: Any, rotations: Any, top: float) -> Any:
    """Require full plan coverage on entry, including omitted visual details."""
    import numpy as np

    gap = np.full(len(p), np.inf)
    for name, world in _world_vertices(local, p, rotations):
        bottom = world[:, 2].min(axis=1) - top
        # Inside the rim every vertex must lie within the full opening.
        entering = bottom <= 0.42001
        if np.any(
            abs(world[entering, :2] - np.array([[0.43], [0]]))
            >= np.array([[0.36999], [0.25199]])
        ):
            raise ValueError(f"Insufficient guide clearance for {name}")
        if name.startswith("Band"):
            gap = np.minimum(gap, bottom)
        elif bottom.min() <= 1e-5:
            raise ValueError(f"Unexpected seat approach by {name}")
    if gap.min() < -0.001:
        raise ValueError("Excessive band penetration")
    return gap


def _measure(
    frames: list[Frame],
    local: dict[str, Any],
    top: float,
    contacts: list[tuple[Reaction, ...]],
) -> Trial:
    """Reconstruct endpoint gaps from compiled vertices, independent of candidates."""
    p, rotations = _poses(
        [f.block.position_m for f in frames], [f.block.rotation_wxyz for f in frames]
    )
    gap = _gaps(local, p, rotations, top)
    line_z = _check_balance(frames, contacts, p, rotations)
    for g, rows in zip(gap[:-1], contacts, strict=True):
        if (rows and abs(g - min(c.distance_m for c in rows)) > 1e-5) or (
            not rows and g < -1e-5
        ):
            raise ValueError("Contact depth disagrees with input gap")
    bands = tuple(
        tuple(
            Contact(
                c.solid, c.position_m, c.normal, c.distance_m, c.speed_m_s, c.normal_n
            )
            for c in rows
        )
        for rows in contacts
    )
    return Trial(tuple(frames), tuple(map(float, gap)), bands, line_z)


def _simulate(commands: list[Pair], refined: bool, tau_s: float) -> Trial:
    model, solver = _receiver(tau_s)
    m = solver.mj_model
    ids, local = _inspect(m, tau_s)
    contacts = []

    def observe(data: Any, start: Sample, limit: int, line: int) -> float:
        tension, points = _reactions(
            data, start, ids, limit, line, "Seat", ("Band0", "Band1")
        )
        _check_bands(points, data.xipos[2], data.xmat[2].reshape(3, 3))
        contacts.append(points)
        return tension

    frames = _play(model, solver, commands, refined, observe)
    seat = ids["Seat"]
    return _measure(
        frames, local, float(m.geom_pos[seat, 2] + m.geom_size[seat, 2]), contacts
    )


def run(case: str, *, refined: bool = False, time_constant_s: float = 0.020) -> Trial:
    """Lower the free block into the receiver from reset on CPU.

    Args:
        case: "stop" for the zero request, "short" for a 480 mm descent
            or "seat" for a downward request during the final second.
        time_constant_s: Contact regularisation, 0.016, 0.020 or 0.024 s.
        refined: Halve the 2 ms solver step at fixed command timing.

    Raises:
        ValueError: Unknown case, unsupported time constant or invalid evidence.
        TypeError: Non-boolean grid flag.
        RuntimeError: Missing optional engine.
    """
    if not isinstance(case, str) or case not in ("seat", "stop", "short"):
        raise ValueError("Expected seat, stop or short")
    if not isinstance(refined, bool):
        raise TypeError("Expected a boolean refined flag")
    if not isinstance(time_constant_s, float) or time_constant_s not in (
        0.016,
        0.020,
        0.024,
    ):
        raise ValueError("Expected contact time constant 0.016, 0.020 or 0.024 s")
    return _simulate(_descent(case), refined, time_constant_s)


def _descent(case: str) -> list[Pair]:
    commands = _commands("travel")
    if case == "short":
        commands = [(x, z * 0.96) for x, z in commands]
    if case == "seat":
        commands[3750:] = [(0.0, -0.010)] * 500
    return commands


def _report(case: str, trial: Trial) -> None:
    from statistics import fmean

    frames = trial.frames
    dt = frames[1].block.time_s
    tail = round(0.5 / dt)
    seat = trial.seat_z_n
    print(f"{case}: {trial.outcome} | minimum gap {min(trial.gap_m) * 1000:+.3f} mm")
    if any(seat):
        closure = next(i for i, g in enumerate(trial.gap_m) if g <= 0)
        candidate = next(i for i, rows in enumerate(trial.contacts) if rows)
        loaded = next(i for i, f in enumerate(seat) if f > 0)
        point = min(
            (c for c in trial.contacts[loaded] if c.normal_n > 0),
            key=lambda c: c.speed_m_s,
        )
        breaks = sum(a > 0 and b == 0 for a, b in pairwise(seat))
        print(
            f"  closure [{(closure - 1) * dt:.3f}, {closure * dt:.3f}] s, "
            f"candidate {candidate * dt:.3f} s, first load {loaded * dt:.3f} s "
            f"on {point.band} at {1000 * point.speed_m_s:+.2f} mm/s"
        )
        print(
            f"  Peak seat {max(seat):.2f} N, impulse {sum(seat) * dt:.3f} N s, "
            f"{breaks} breaks in positive load"
        )
    bands = [
        fmean(
            sum(c.normal_n * c.normal[2] for c in rows if c.band == band)
            for rows in trial.contacts[-tail:]
        )
        for band in ("Band0", "Band1")
    ]
    drive = fmean(f.effort_n[1] for f in frames[-tail:] if f.effort_n is not None)
    print(
        f"  Last 0.5 s means in N: seat {fmean(seat[-tail:]):.2f} "
        f"(Band0 {bands[0]:.2f}, Band1 {bands[1]:.2f}), "
        f"line {fmean(trial.line_z_n[-tail:]):.2f}, drive {drive:.2f}"
    )


def _compare(refined: bool) -> None:
    print(f"Seat transfer at {1 if refined else 2} ms over 8.5 s")
    for case, expected in (("stop", "touch"), ("seat", "partial"), ("short", "clear")):
        trial = run(case, refined=refined)
        _report(case, trial)
        if trial.outcome != expected:
            raise ValueError(f"Unexpected {case} result")
        stride = 2 if refined else 1
        commands = [
            f.input_m_s for f in trial.frames[1::stride] if f.input_m_s is not None
        ]
        if _simulate(commands, refined, 0.020) != trial:
            raise ValueError(f"Reset mismatch for {case}")
    print("Exact replay from reset with recorded inputs")


if __name__ == "__main__":
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    for refined in (False, True):
        _compare(refined)
