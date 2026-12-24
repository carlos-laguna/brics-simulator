"""Run and replay the three fixed CPU releases at two step sizes."""

import argparse
from math import asin

from . import Sample, run


def _forces(samples: list[Sample]) -> list[float]:
    """Index completed forces by their input step, starting at zero."""
    forces = [s.tension_n for s in samples[1:] if s.tension_n is not None]
    if len(forces) != len(samples) - 1:
        raise ValueError("Missing line forces")
    return forces


def _report(refined: bool) -> None:
    hang = run("hang", refined=refined)
    swing = run("swing", refined=refined)
    unload = run("unload", refined=refined)
    for case, trace in (("hang", hang), ("swing", swing), ("unload", unload)):
        if run(case, refined=refined) != trace:
            raise ValueError(f"Reset mismatch for {case}")

    load = _forces(hang)
    pitch = [
        asin(2 * (i * k + w * j)) for w, i, j, k in (s.rotation_wxyz for s in swing)
    ]
    forces = _forces(unload)
    changes = [
        i for i in range(1, len(forces)) if (forces[i] > 0) != (forces[i - 1] > 0)
    ]
    if (
        len(changes) != 2
        or forces[0] == 0
        or min(s.span_m for s in unload) >= 0.75 - 1e-6
    ):
        raise ValueError("Expected unloading, geometric slack and reloading")
    off, on = changes
    dt = unload[1].time_s

    def bracket(index: int) -> str:
        return f"[{1000 * (index - 1) * dt:.2f}, {1000 * index * dt:.2f}] ms"

    print(f"Hang and swing at {1000 * hang[1].time_s:g} ms, unload at {1000 * dt:g} ms")
    print(
        f"  Hang   {load[0]:.3f} N on first step, {load[-1]:.3f} N settled, "
        f"{1000 * (hang[-1].span_m - 0.75):.4f} mm extension"
    )
    print(
        f"  Swing  X offset {1000 * (swing[0].position_m[0] - 0.43):+.2f} to "
        f"{1000 * (swing[-1].position_m[0] - 0.43):+.2f} mm, "
        f"minimum pitch {min(pitch):.5f} rad"
    )
    print(
        f"  Line   unloaded {bracket(off)}, reloaded {bracket(on)}, "
        f"max slack {1000 * (0.75 - min(s.span_m for s in unload)):.3f} mm, "
        f"peak {max(forces[on:]):.2f} N, total {dt * sum(forces):.4f} N s"
    )
    print("  Exact replay after reset for all three cases")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    for refined in (False, True):
        _report(refined)
