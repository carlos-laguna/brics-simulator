"""Draw a suspended block loading the seat and striking the right guide on CPU."""

import argparse
from pathlib import Path
from xml.sax.saxutils import escape

from . import seat, strike
from .motion import Vec3
from .snapshots import Comparison, Snapshot, compare
from .travel import Pair


def _outline(points: tuple[Vec3, ...], axis: int) -> str:
    """Project a convex solid by taking the hull of all its vertices."""
    projected = sorted({(p[0] * 1000, -p[axis] * 1000) for p in points})

    def chain(ordered: list[Pair]) -> list[Pair]:
        edge: list[Pair] = []
        for x, y in ordered:
            while len(edge) >= 2:
                (u, v), (a, b) = edge[-2:]
                if (a - u) * (y - v) > (b - v) * (x - u):
                    break
                edge.pop()
            edge.append((x, y))
        return edge[:-1]

    hull = chain(projected) + chain(projected[::-1])
    return " ".join(f"{x:.6f},{y:.6f}" for x, y in hull)


def _panel(
    name: str,
    scene: Snapshot,
    box: tuple[int, int, int, int],
    centre_mm: Pair,
    scale: float,
    *,
    plan: bool = False,
) -> str:
    """Clip an isotropic projection. Local SVG coordinates are world mm."""
    x, y, width, height = box
    cx, cy = centre_mm
    w, h = width / scale, height / scale
    axis = 1 if plan else 2
    lines = [
        f'<rect x="{x}" y="{y}" width="{width}" height="{height}" fill="#f0f4f6"/>',
        (
            f'<svg id="{name}" x="{x}" y="{y}" width="{width}" height="{height}" '
            f'viewBox="{cx - w / 2} {-cy - h / 2} {w} {h}" overflow="hidden">'
        ),
    ]
    # The plan looks through the casting to its underside. Show the seat
    # behind the walls. A front or rear wall would hide the XZ approach.
    solids = dict(scene.solids)
    for part in (
        "Seat",
        "Front",
        "Rear",
        "Left",
        "Right",
        "Casting",
        "Band0",
        "Band1",
        "Rivet0_0",
        "Rivet0_1",
        "Rivet1_0",
        "Rivet1_1",
    ):
        if not plan and part in ("Front", "Rear"):
            continue
        points = _outline(solids[part], axis)
        colour = "#9daeba"
        if part == "Seat" and plan:
            colour = "#e1e8ed"
        elif part == "Casting":
            colour = "#a2d6d3"
        elif part.startswith("Band"):
            colour = "#36827f"
        elif part.startswith("Rivet"):
            colour = "#173449"
        lines.append(
            f'<polygon data-solid="{part}" fill="{colour}" points="{points}"/>'
        )
    if not plan:
        a, _, b = scene.start.support_m
        u, _, v = scene.eye_m
        lines.append(
            f'<line x1="{a * 1000:.6f}" y1="{-b * 1000:.6f}" '
            f'x2="{u * 1000:.6f}" y2="{-v * 1000:.6f}" stroke="#143b54" '
            'stroke-width="2" vector-effect="non-scaling-stroke"/>'
        )
        for label, px, py in (("support", a, b), ("eye", u, v)):
            lines.append(
                f'<circle data-pin="{label}" cx="{px * 1000:.6f}" cy="{-py * 1000:.6f}" '
                f'r="{4 / scale}" fill="#143b54"/>'
            )
    # Keep the plan markers inside the 9 mm clearance to the end walls.
    size = 0.48 if plan else 1
    for c in scene.contacts:
        # The reported point is the midpoint. Offset neither symbol for
        # readability, even when two projections coincide.
        for side, sign, radius in (("fixed", -1, 5), ("moving", 1, 2.7)):
            dx = sign * c.normal[0] * c.distance_m / 2
            dy = sign * c.normal[axis] * c.distance_m / 2
            px = (c.position_m[0] + dx) * 1000
            py = -(c.position_m[axis] + dy) * 1000
            colour = "#af350d" if c.normal_n > 0 else "#455466"
            fill = "white" if side == "fixed" else colour if c.normal_n > 0 else "none"
            lines.append(
                f'<circle data-side="{side}" cx="{px:.6f}" cy="{py:.6f}" '
                f'r="{size * radius / scale}" stroke="{colour}" fill="{fill}" '
                f'stroke-width="{1.6 * size}" vector-effect="non-scaling-stroke"/>'
            )
    return "\n".join([*lines, "</svg>"])


def _text(x: int, y: int, text: str, style: str = "") -> str:
    return f'<text x="{x}" y="{y}" class="{style}">{escape(text)}</text>'


def _time(scene: Snapshot) -> str:
    return f"{scene.start.block.time_s:.3f} s"


def _load(scene: Snapshot) -> float:
    return sum(c.normal_n * c.normal[2] for c in scene.contacts)


def _locations(at: Snapshot) -> tuple[int, str]:
    """Pair opposing loaded points at the displayed precision in mm."""
    contacts = [c for c in at.contacts if c.normal_n > 0]
    xy = {
        (round(c.position_m[0] * 1000, 2), round(c.position_m[1] * 1000, 2))
        for c in contacts
    }
    if (
        not xy
        or any(v == 0 for _, v in xy)
        or xy != {(u, -v) for u, v in xy}
        or len(xy) != len(contacts)
    ):
        raise ValueError("Expected distinct paired points at the displayed precision")
    coordinates = "    /    ".join(f"{u:.2f}, ±{v:.2f}" for u, v in sorted(xy) if v > 0)
    return len(contacts), coordinates


def _event(
    name: str, before: Snapshot, at: Snapshot, y: int, after: tuple[str, str]
) -> str:
    seat = name == "seat"
    title = "01   Partial seating" if seat else "02   Miss at the right guide"
    request = (
        "30 mm return   /   500 mm down, then −10 mm/s"
        if seat
        else ("16 mm return   /   88 mm down, then 30 mm up")
    )
    detail = (160, 147) if seat else (800, 567)
    pair = "Band1 on the seat" if seat else "Casting on the inner top edge"
    count, coordinates = _locations(at)
    pin_y = round(80 + 205 + (0.91 - at.start.support_m[2]) * 250)
    eye_y = round(80 + 205 + (0.91 - at.eye_m[2]) * 250)
    x = 680
    return "\n".join(
        [
            f'<g transform="translate(0 {y})">',
            _text(32, 32, title, "title"),
            _text(x, 31, request, "note"),
            _text(32, 68, "Front   /   X →   Z ↑", "label"),
            _text(292, 68, "Plan   /   X →   Y ↑     ·     1.6×", "label"),
            _panel(name + "-front", at, (32, 80, 232, 410), (430, 910), 0.25),
            '<path d="M49 114v8m0 -4h50m0 -4v8" stroke="#153549" stroke-width="2"/>',
            _text(45, 106, "200 mm", "note"),
            _text(164, pin_y + 5, "Support", "note"),
            _text(164, eye_y + 5, "Eye", "note"),
            _panel(name + "-plan", at, (292, 80, 352, 244), (430, 0), 0.4, plan=True),
            _text(436, 208, "Casting", "label"),
            _text(292, 354, "Contact detail   /   X–Z     ·     12×", "label"),
            _panel(name + "-detail", at, (292, 367, 352, 123), detail, 3),
            _text(x, 83, "FIRST LOADED INPUT", "kicker"),
            _text(x, 120, _time(at), "time"),
            _text(875, 118, f"Reported at {at.end.block.time_s:.3f} s", "label"),
            _text(x, 160, pair, "title"),
            _text(
                x,
                193,
                f"Receiver  {_load(at):.2f} N     /     Line  {at.line_z_n:.2f} N",
                "label",
            ),
            _text(
                x,
                225,
                f"{count} loaded points   ·   X, Y in mm",
            ),
            _text(x, 253, coordinates),
            _text(
                x,
                281,
                f"Gap {at.gap_m * 1e6:+.2f} µm    /    Pin span {at.start.block.span_m * 1000:.3f} mm",
            ),
            _text(x, 330, "PREVIOUS INPUT", "kicker"),
            _text(
                x,
                360,
                f"{_time(before)}    ·    gap {before.gap_m * 1e6:+.2f} µm    ·    no contact",
            ),
            _text(x, 406, "AFTER FIRST LOAD", "kicker"),
            _text(x, 436, after[0]),
            _text(x, 465, after[1]),
            "</g>",
        ]
    )


def _description(result: Comparison) -> str:
    a, b, off = result.seat, result.strike, result.unloaded
    return (
        f"Band1 loads the seat at {_time(a)}, reported at {a.end.block.time_s:.3f} s. "
        f"Loaded points (X, Y in mm) {_locations(a)[1]}. "
        f"The seat supplies {_load(a):.2f} N upwards and the line {a.line_z_n:.2f} N. "
        f"From 8 to 8.5 s the seat carries {result.mean_seat_n:.2f} N and the "
        f"line {result.mean_line_n:.2f} N on average. The casting hits the right guide "
        f"at {_time(b)}, reported at {b.end.block.time_s:.3f} s. "
        f"Loaded points (X, Y in mm) {_locations(b)[1]}. "
        f"The guide supplies {_load(b):.2f} N upwards and the line {b.line_z_n:.2f} N. "
        f"The last candidate at {_time(off)} carries zero load. The block clears. "
        f"The centred descent stays clear, with {result.clear.gap_m * 1000:.2f} mm "
        f"to the right at {_time(result.clear)}."
    )


def draw(result: Comparison) -> str:
    """Return a standalone SVG from a checked comparison without stepping.

    Args:
        result: The immutable comparison returned by snapshots.compare.

    Raises:
        ValueError: The point labels would be ambiguous at 0.01 mm precision.
    """
    a, b = result.seat, result.strike
    late, clear = result.supported, result.clear
    free, off = result.separated, result.unloaded
    dt_ms = (a.end.block.time_s - a.start.block.time_s) * 1000
    return "\n".join(
        [
            f"""<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="1490"
 viewBox="0 0 1160 1490" role="img" aria-labelledby="title description">
<title id="title">Where the suspended block takes load</title>
<desc id="description">{_description(result)}</desc>
<style>
text {{ font: 17px sans-serif; fill: #19384a }}
.title {{ font-size: 23px; font-weight: bold }}
.label {{ font-size: 17px; font-weight: bold }}
.note {{ font-size: 16px; fill: #385363 }}
.time {{ font-size: 32px; fill: #a6320b; font-weight: bold }}
.kicker {{ font-size: 14px; font-weight: bold; letter-spacing: 1.3px; fill: #196662 }}
polygon {{ stroke: #294656; stroke-width: 0.85; vector-effect: non-scaling-stroke }}
</style>
<rect width="1160" height="1490" fill="white"/>
<rect width="1160" height="88" fill="#153549"/>
<text x="32" y="38" style="font:bold 28px sans-serif;fill:white">Where the suspended block takes load</text>
<text x="32" y="69" style="fill:white">BRICS   /   CPU   ·   {dt_ms:.0f} ms steps   ·   World axes in mm   ·   Upward forces on the block in N</text>
<path d="M32 147H1128 M32 661H1128 M32 1175H1128" stroke="#9daeba"/>""",
            _text(
                32,
                114,
                "Front and detail omit the front and rear walls. Plan shows hidden points. All magnifications refer to the front view.",
                "note",
            ),
            _text(
                32,
                137,
                "Ring = receiver   ·   Centre = block (filled if loaded)   ·   Symbols enlarged and may coincide. Negative gaps indicate penetration.",
                "note",
            ),
            _event(
                "seat",
                result.before_seat,
                a,
                151,
                (
                    "Both bands support the block. 8.0–8.5 s means",
                    f"Seat {result.mean_seat_n:.2f} N   /   taut line {result.mean_line_n:.2f} N",
                ),
            ),
            _event(
                "strike",
                result.before_strike,
                b,
                665,
                (
                    "Loading stops and resumes before recovery.",
                    "The final candidate carries zero load.",
                ),
            ),
            _text(32, 1210, "Both bands   /   " + _time(late), "label"),
            _text(32, 1237, f"Plan   ·   1.6×   ·   seat {_load(late):.2f} N", "note"),
            _panel("supported", late, (32, 1250, 328, 220), (430, 0), 0.4, plan=True),
            _text(394, 1210, "Right guide   /   X–Z   ·   10×", "label"),
            _text(394, 1237, _time(off) + "   ·   candidate only, 0 N", "note"),
            _panel("unloaded", off, (394, 1250, 338, 80), (800, 567), 2.5),
            _text(
                394,
                1357,
                _time(free) + f"   ·   gap {free.gap_m * 1000:.2f} mm",
                "note",
            ),
            _panel("separated", free, (394, 1370, 338, 100), (800, 580), 2.5),
            _text(768, 1210, "Centred control   /   X–Z   ·   10×", "label"),
            _text(768, 1237, _time(clear) + "   ·   lowest casting, 0 N", "note"),
            _panel("centred", clear, (768, 1250, 360, 100), (800, 567), 2.5),
            _text(768, 1379, f"Right clearance  {clear.gap_m * 1000:.2f} mm"),
            _text(768, 1409, "Same 88 mm descent, full return."),
            _text(768, 1440, "No contact at any input."),
            "</svg>",
        ]
    )


def write(target: Path, *, refined: bool = False) -> str:
    """Run three CPU trials, save the comparison and return its text alternative.

    Args:
        target: A new .svg file in an existing directory.
        refined: Use 1 ms steps instead of 2 ms with unchanged command timing.

    Raises:
        TypeError: Non-boolean grid selection.
        ValueError: Invalid extension, records or geometry.
        OSError: Existing destination or write failure.
        RuntimeError: Missing simulation dependency.
    """
    if not isinstance(refined, bool):
        raise TypeError("Expected a boolean refined flag")
    if target.suffix != ".svg":
        raise ValueError("Choose a new .svg file")
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"Destination already exists: {target}")
    comparison = compare(
        seat.run("seat", refined=refined),
        strike.run("offset", refined=refined),
        strike.run("centred", refined=refined),
    )
    svg = draw(comparison)
    with target.open("x", encoding="utf-8") as stream:
        stream.write(svg)
    return _description(comparison)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", type=Path, help="new .svg file")
    parser.add_argument("--refined", action="store_true", help="use 1 ms steps")
    args = parser.parse_args()
    try:
        print(write(args.target, refined=args.refined))
    except (ValueError, OSError) as error:
        parser.exit(1, f"{error}\n")
