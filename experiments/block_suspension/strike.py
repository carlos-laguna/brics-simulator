"""Measure a deliberate strike on the right guide during a shallow descent."""

from dataclasses import dataclass
from typing import Any

from experiments.hook_load.fit import Bounds

from .guide import Clearance, _clearances, _right
from .motion import Sample
from .reactions import Reaction, _check_balance, _poses, _reactions
from .receiver import _inspect, _receiver
from .travel import Frame, Pair, _commands, _play, _rise


@dataclass(frozen=True)
class Trial:
    """Copied endpoints, casting clearances and input-stage candidates.

    contacts[i] acts on frames[i] over the step ending at frames[i+1].
    That endpoint reports the command, effort and tension for the step.
    line_z_n[i] is the upward line component on the block at input i.
    """

    frames: tuple[Frame, ...]
    clearances: tuple[Clearance, ...]
    contacts: tuple[tuple[Reaction, ...], ...]
    line_z_n: tuple[float, ...]

    @property
    def normal_n(self) -> tuple[float, ...]:
        """Return aggregate compressive load at each input."""
        return tuple(sum(c.normal_n for c in row) for row in self.contacts)

    @property
    def impulse_n_s(self) -> float:
        """Integrate the normal load over all intervals, including recontacts."""
        return sum(self.normal_n) * self.frames[1].block.time_s

    @property
    def outcome(self) -> str:
        """Classify the sampled encounter independently of the requested offset."""
        tail = round(0.5 / self.frames[1].block.time_s)
        if (
            any(self.contacts[-tail:])
            or min(c.bottom_m for c in self.clearances[-tail - 1 :]) <= 0.005
        ):
            return "unresolved"
        if not any(self.contacts):
            entry = [c for c in self.clearances if c.bottom_m <= 1e-5]
            if any(c.bottom_m < -1e-5 for c in entry) and all(
                c.overlap_m < -1e-5 for c in entry
            ):
                return "clear"
            return "unresolved"

        loads = self.normal_n
        if max(loads) <= 1 or self.impulse_n_s <= 0.01:
            return "unresolved"
        i = next(i for i, force in enumerate(loads) if force > 0)
        if i == 0:
            return "unresolved"
        before, at = self.clearances[i - 1 : i + 1]
        if (
            before.gap_m is not None
            and before.gap_m > 0
            and at.gap_m is not None
            and at.gap_m <= 0
            and at.overlap_m > 0.0005
            and any(c.gap_m is not None and c.gap_m < -1e-5 for c in self.clearances)
            and any(c.normal_n > 0 and c.speed_m_s < -0.002 for c in self.contacts[i])
        ):
            return "strike"
        return "unresolved"


def _approach(offset_m: float) -> list[Pair]:
    """Keep the outward stroke, shorten the return and reverse above the seat."""

    def depth(i: int) -> float:
        return 0.088 * _rise(i, 2250, 925) - 0.030 * _rise(i, 3175, 300)

    return [
        (x * (1 - offset_m / 0.030) if x < 0 else x, (depth(i) - depth(i + 1)) / 0.002)
        for i, (x, _) in enumerate(_commands("travel"))
    ]


def _check_top(
    points: tuple[Reaction, ...], wall: Bounds, centre: Any, rotation: Any
) -> None:
    """Resolve each midpoint to the finite guide top and bevelled underside."""
    import numpy as np

    (left, front, _), (right, back, top) = wall
    for c in points:
        half = np.array(c.normal) * (c.distance_m / 2)
        x, y, z = c.position_m - half
        a, b, h = rotation.T @ (c.position_m + half - centre)
        # At the inner top edge the upward normal can follow the pitched
        # underside. A side normal fails the common direction check.
        if not (
            left - 1e-5 <= x <= right + 1e-5
            and front + 1e-5 < y < back - 1e-5
            and abs(z - top) <= 1e-5
            and abs(h + 0.150) <= 1e-5
            and abs(a) <= 0.24001
            and abs(b) <= 0.36001
            and abs(a) + abs(b) <= 0.58001
        ):
            raise ValueError("Invalid guide top or casting witness")


def _simulate(commands: list[Pair], refined: bool, tau_s: float) -> Trial:
    model, solver = _receiver(tau_s)
    m = solver.mj_model
    ids, local = _inspect(m, tau_s)
    wall = _right(m, ids)
    contacts = []

    def observe(data: Any, start: Sample, limit: int, line: int) -> float:
        tension, points = _reactions(
            data, start, ids, limit, line, "Right", ("Casting",)
        )
        contacts.append(points)
        return tension

    frames = _play(model, solver, commands, refined, observe)
    return _measure(frames, local, wall, contacts)


def _measure(
    frames: list[Frame],
    local: dict[str, Any],
    wall: Bounds,
    contacts: list[tuple[Reaction, ...]],
) -> Trial:
    """Check copied reactions against the finite guide and both bodies."""
    p, rotations = _poses(
        [f.block.position_m for f in frames], [f.block.rotation_wxyz for f in frames]
    )
    gaps = _clearances(local, p, rotations, wall)
    if frames[0].support_m[2] - min(f.support_m[2] for f in frames) > 0.090:
        raise ValueError("Support descended more than 90 mm")
    for i, points in enumerate(contacts):
        gap = gaps[i].gap_m
        if points:
            _check_top(points, wall, p[i], rotations[i])
            if gap is None or abs(gap - min(c.distance_m for c in points)) > 1e-5:
                raise ValueError("Guide depth disagrees with input gap")
        elif gap is not None and gap < -1e-5:
            raise ValueError("Missing guide contact")
    line_z = _check_balance(frames, contacts, p, rotations)
    return Trial(tuple(frames), gaps, tuple(contacts), line_z)


def run(case: str, *, refined: bool = False, time_constant_s: float = 0.020) -> Trial:
    """Lower and recover the support from reset on CPU.

    Args:
        case: "centred", "offset" or "nearby" for a requested horizontal
            displacement of 0, +14 or +13 mm after the return.
        refined: Use 1 ms steps with the same 2 ms inputs.
        time_constant_s: Contact regularisation, 0.016, 0.020 or 0.024 s.

    Returns:
        An independent record including reset and the whole 8.5 s approach.

    Raises:
        ValueError: Unknown case, invalid time constant or inconsistent evidence.
        TypeError: Non-boolean grid flag.
        RuntimeError: Missing optional engine.
    """
    offsets = {"centred": 0.0, "offset": 0.014, "nearby": 0.013}
    if not isinstance(case, str) or case not in offsets:
        raise ValueError("Expected centred, offset or nearby")
    if not isinstance(refined, bool):
        raise TypeError("Expected a boolean refined flag")
    if not isinstance(time_constant_s, float) or time_constant_s not in (
        0.016,
        0.020,
        0.024,
    ):
        raise ValueError("Expected contact time constant 0.016, 0.020 or 0.024 s")
    return _simulate(_approach(offsets[case]), refined, time_constant_s)


def _report(case: str, trial: Trial) -> None:
    from math import asin

    dt = trial.frames[1].block.time_s
    if trial.outcome == "clear":
        entry = [c for c in trial.clearances if c.bottom_m <= 0]
        print(
            f"{case}: clear | casting reaches {-min(c.bottom_m for c in entry) * 1000:.2f} mm "
            f"below the top, minimum right gap during entry "
            f"{-max(c.overlap_m for c in entry) * 1000:.2f} mm, no contacts"
        )
        return
    force = trial.normal_n
    closure = next(
        i
        for i, c in enumerate(trial.clearances)
        if c.gap_m is not None and c.gap_m <= 0
    )
    candidate = next(i for i, row in enumerate(trial.contacts) if row)
    loaded = [i for i, f in enumerate(force) if f > 0]
    i = loaded[0]
    point = min(
        (c for c in trial.contacts[i] if c.normal_n > 0), key=lambda c: c.speed_m_s
    )
    block = trial.frames[i].block
    w, a, b, c = block.rotation_wxyz
    pitch = asin(2 * (a * c + w * b))
    depth = max(-c.distance_m for row in trial.contacts for c in row)
    print(f"{case}: strike | {point.solid} on {point.surface} top")
    print(
        f"  closure [{(closure - 1) * dt:.3f}, {closure * dt:.3f}] s, "
        f"candidate {candidate * dt:.3f} s, first load {i * dt:.3f} s "
        f"(reported {(i + 1) * dt:.3f} s)"
    )
    print(
        f"  Centre X offset {(block.position_m[0] - 0.43) * 1000:+.2f} mm, "
        f"pitch {pitch * 1000:+.2f} mrad, "
        f"projected overlap {trial.clearances[i].overlap_m * 1000:.2f} mm"
    )
    print(
        f"  Incoming point {point.speed_m_s * 1000:+.2f} mm/s, normal Z {point.normal[2]:.6f}, "
        f"peak penetration {depth * 1000:.3f} mm"
    )
    starts = [j for j in loaded if j == 0 or force[j - 1] == 0]
    ends = [j + 1 for j in loaded if j + 1 == len(force) or force[j + 1] == 0]
    intervals = ", ".join(
        f"[{dt * start:.3f}, {dt * end:.3f})"
        for start, end in zip(starts, ends, strict=True)
    )
    print(f"  Sampled positive-load intervals (s) {intervals}")
    print(
        f"  Peak normal {max(force):.2f} N, impulse {trial.impulse_n_s:.3f} N s, "
        f"last load at input {loaded[-1] * dt:.3f} s, separated in final 0.5 s"
    )


def _compare(refined: bool) -> None:
    print(f"Guide approach at {1 if refined else 2} ms over 8.5 s")
    centred = run("centred", refined=refined)
    offset = run("offset", refined=refined)
    for case, trial, expected in (
        ("centred", centred, "clear"),
        ("offset", offset, "strike"),
    ):
        if trial.outcome != expected:
            raise ValueError(f"Unexpected {case} result: {trial.outcome}")
        _report(case, trial)
        stride = 2 if refined else 1
        commands = [
            f.input_m_s for f in trial.frames[1::stride] if f.input_m_s is not None
        ]
        if _simulate(commands, refined, 0.020) != trial:
            raise ValueError(f"Reset mismatch for {case}")
    print("Exact replay from reset with recorded inputs after the other case")


if __name__ == "__main__":
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    for refined in (False, True):
        _compare(refined)
