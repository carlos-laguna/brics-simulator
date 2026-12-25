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
    p, rotations = _poses(
        [f.block.position_m for f in frames], [f.block.rotation_wxyz for f in frames]
    )
    gaps = _clearances(local, p, rotations, wall)
    if min(f.support_m[2] for f in frames) < 1.660:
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
