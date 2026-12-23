"""Draw the measured receiver section at home X = 0.700 m."""

import argparse
import hashlib
import math
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

from .fit import RECEIVER, block_design
from .reference import Vec3, check_values

X_M = 0.700


@dataclass(frozen=True)
class Rectangle:
    """Limits of a rectangular cut in the home YZ plane, in metres."""

    front_m: float
    rear_m: float
    bottom_m: float
    top_m: float


def cut(edges_m: Iterable[tuple[Vec3, Vec3]]) -> Rectangle | None:
    """Return the section limits of one solid, or None for a miss.

    Args:
        edges_m: Edges of a checked convex solid in home metres. Each pair
            gives two XYZ endpoints. Shared edges may occur more than once.

    Raises:
        ValueError: Non-finite coordinates or intersection.
    """
    points = []
    for a, b in edges_m:
        if not all(math.isfinite(v) for v in (*a, *b)):
            raise ValueError("Non-finite edge")
        # Keep exact endpoints, including both ends of a coplanar edge.
        # A nearby vertex must still be interpolated on the crossing edge.
        for x, y, z in (a, b):
            if x == X_M:
                points.append((y, z))
        if a[0] > b[0]:
            a, b = b, a
        if a[0] < X_M < b[0]:
            span = b[0] - a[0]
            t = (X_M - a[0]) / span
            y = a[1] + t * (b[1] - a[1])
            z = a[2] + t * (b[2] - a[2])
            if not all(map(math.isfinite, (span, y, z))):
                raise ValueError("Non-finite intersection")
            points.append((y, z))
    if not points:
        return None
    ys, zs = zip(*points)
    return Rectangle(min(ys), max(ys), min(zs), max(zs))


@dataclass(frozen=True)
class Section:
    """Source digest, block revision, pose and a fresh map of cut parts."""

    sha256: str

    revision: int
    pose: str
    parts: dict[str, Rectangle]


def measure(source: Path) -> Section:
    """Measure a saved receiver layer at home X = 0.700 m without judging fit.

    Args:
        source: Standalone USDA of either depth at home or moved.

    Raises:
        ValueError: The design or measured section differs from the reference.
        OSError: The source could not be read.
        Tf.ErrorException: OpenUSD could not open the layer.
    """
    from pxr import Sdf, Usd

    from .check_receiver import read_sample

    # Opening the path can reuse a layer with unsaved changes. Parse the
    # same saved bytes we identify in the drawing, even in a live session.
    data = source.read_bytes()
    layer = Sdf.Layer.CreateAnonymous("receiver.usda")
    if not layer.ImportFromString(data.decode("utf-8")):
        raise ValueError("Expected a receiver USDA")
    sample = read_sample(Usd.Stage.Open(layer))
    parts = {}
    for name, edges in sample.edges_m.items():
        part = cut(edges)
        if part is not None:
            parts[name] = part

    # Only here do all eight cuts span their full design Y and Z ranges.
    # Verify the measured result against the independent home elevations.
    _, block = block_design(sample.revision)
    reference = {**RECEIVER, **block, "Proxy": block["Casting"]}
    expected = {name for name, (lo, hi) in reference.items() if lo[0] < X_M < hi[0]}
    if parts.keys() != expected:
        raise ValueError(f"Unexpected section parts: {sorted(parts.keys() ^ expected)}")
    for name, part in parts.items():
        lo, hi = reference[name]
        check_values(
            name + " section",
            (part.front_m, part.rear_m, part.bottom_m, part.top_m),
            (lo[1], hi[1], lo[2], hi[2]),
        )
    return Section(
        hashlib.sha256(data).hexdigest(), sample.revision, sample.pose, parts
    )


def _svg(section: Section) -> str:
    """Draw the same measured profile at full scale and in two cropped views."""
    digest = section.sha256
    parts = section.parts
    front = parts["Front"].rear_m
    rear = parts["Rear"].front_m
    band, casting, proxy = parts["Band0"], parts["Casting"], parts["Proxy"]
    lower, upper = parts["Rivet0_0"], parts["Rivet0_1"]
    seat = parts["Seat"].top_m
    front_gap = lower.front_m - front
    rear_gap = rear - band.rear_m
    opening = (rear - front) * 1000
    depth = (casting.rear_m - casting.front_m) * 1000
    height = (casting.top_m - casting.bottom_m) * 1000
    upper_z = (upper.top_m + upper.bottom_m) * 500
    lower_z = (lower.top_m + lower.bottom_m) * 500

    def gap(value_m: float) -> str:
        return f"{value_m * 1000:+.3f} mm"

    # SVG uses a downward vertical axis. One profile unit represents 1 mm.
    def rect(name: str, part: Rectangle, style: str) -> str:
        width = part.rear_m - part.front_m
        height = part.top_m - part.bottom_m
        return (
            f'<rect id="{name}" x="{part.front_m * 1000:.4f}" '
            f'y="{-part.top_m * 1000:.4f}" width="{width * 1000:.4f}" '
            f'height="{height * 1000:.4f}" {style}/>'
        )

    profile = [
        rect("Front", parts["Front"], 'fill="#f6c183"'),
        rect("Rear", parts["Rear"], 'fill="#f6c183"'),
        rect("Seat", parts["Seat"], 'fill="#b4c8d4"'),
        rect("Band0", band, 'fill="#304b63"'),
        rect("Casting", casting, 'fill="#116a70"'),
        rect(
            "Proxy",
            proxy,
            'fill="none" stroke="white" stroke-width="1.5" '
            'stroke-dasharray="4 3" vector-effect="non-scaling-stroke"',
        ),
    ]
    for name, rivet in (("Rivet0_0", lower), ("Rivet0_1", upper)):
        profile.append(rect(name, rivet, 'fill="#79c8db"'))
        if rivet.front_m < front:
            overlap = Rectangle(rivet.front_m, front, rivet.bottom_m, rivet.top_m)
            key = "overlap" if rivet is lower else "upper-overlap"
            profile.append(rect(key, overlap, 'fill="url(#hatch)"'))

    title = (
        f"Receiver section · block.lug r{section.revision} · receiver.box r1"
        f" · {section.pose}"
    )
    coordinates = " ".join(
        f"{name} Y {p.front_m * 1000:.3f} to {p.rear_m * 1000:.3f}, "
        f"Z {p.bottom_m * 1000:.3f} to {p.top_m * 1000:.3f}."
        for name, p in parts.items()
    )
    status = "overlap" if front_gap < 0 else "clearance"
    colour = "#aa2735" if front_gap < 0 else "#116a70"
    return f"""<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="810"
 viewBox="0 0 1120 810" role="img" aria-labelledby="title" aria-describedby="details">
<title id="title">{title}</title>
<desc id="details">Vertical cut at home X = {X_M * 1000:.0f} mm. +Y right, +Z up.
Front gaps {gap(front_gap)} lower and {gap(upper.front_m - front)} upper.
Rear gap {gap(rear_gap)}. Proxy gaps {gap(proxy.front_m - front)} front
and {gap(rear - proxy.rear_m)} rear. All coordinates in mm. {coordinates}
Use check_receiver for whole-block fit. Layer SHA-256 {digest}.</desc>
<style>
 text {{ font: 17px sans-serif; fill: #183449 }}
 .heading {{ font-size: 22px; font-weight: bold }}
 .title {{ font-size: 32px; font-weight: bold }}
 .light {{ fill: white }}
 .note {{ font-size: 16px }}
 .end {{ text-anchor: end }}
 .mid {{ text-anchor: middle }}
</style>
<defs>
 <pattern id="hatch" patternUnits="userSpaceOnUse" width="2" height="2">
  <rect width="2" height="2" fill="#b4283b"/>
  <path d="M0 2L2 0" stroke="white" stroke-width=".35"/>
 </pattern>
 <g id="profile">{"".join(profile)}</g>
</defs>
<rect width="1120" height="810" fill="#f6f9fa"/>
<text class="title" x="36" y="49">Receiver section</text>
<text class="end" x="1082" y="44">
 block.lug r{section.revision}  ·  receiver.box r1  /  {section.pose}</text>
<text x="36" y="81">Home X = {X_M * 1000:.0f} mm   ·   +Y right   ·   +Z up
 · All dimensions in mm</text>
<text class="end note" x="1082" y="81">Layer SHA-256   {digest[:12]}…</text>
<path d="M36 103H1084 M620 127V737 M646 444H1082" stroke="#aec3ce"/>

<text class="heading" x="44" y="142">Band0 and its two rivets</text>
<path d="M492 130v10h100v-10" stroke="#183449" stroke-width="2" fill="none"/>
<text class="note mid" x="542" y="130">100 mm</text>
<svg x="48" y="162" width="544" height="440" viewBox="-272 -1067 544 440">
 <use href="#profile"/>
</svg>
<path d="M{320 + front * 1000:.3f} 223h{opening:.3f}" stroke="#183449" stroke-width="1.5"/>
<text class="mid" x="320" y="212">Opening   {opening:.3f}</text>
<g class="mid">
 <text class="heading light" x="320" y="412">Casting {depth:.0f} × {height:.0f}</text>
 <text class="light" x="320" y="444">Dashed outline  /  hidden proxy</text>
</g>
<text class="light" x="141" y="331">Upper rivet · Z {upper_z:.0f}</text>
<text class="light" x="141" y="539">Lower rivet · Z {lower_z:.0f}</text>
<path d="M{320 + upper.rear_m * 1000:.3f} 325H128 M{320 + lower.rear_m * 1000:.3f} 533H128"
 stroke="white" stroke-width="1.5"/>
<path d="M36 629H598" stroke="#aec3ce"/>
<rect x="44" y="653" width="18" height="18" fill="#f6c183"/>
<text x="71" y="668">Guide</text>
<rect x="173" y="653" width="18" height="18" fill="#79c8db"/>
<text x="200" y="668">Rivet</text>
<rect x="292" y="653" width="18" height="18" fill="#304b63"/>
<text x="319" y="668">Band0</text>
<rect x="425" y="653" width="18" height="18" fill="#b4c8d4"/>
<text x="452" y="668">Seat</text>
<text x="44" y="704">
 Seat top Z {seat * 1000:.3f}   ·   Band base Z {band.bottom_m * 1000:.3f}</text>
<text x="44" y="733">
 Casting Z {casting.bottom_m * 1000:.3f}   ·   Proxy gap {gap(proxy.bottom_m - seat)}</text>

<text class="heading" x="650" y="142">Lower rivet · 8×</text>
<text class="heading end" style="fill:{colour}" x="1082" y="142">
 {gap(front_gap)} {status}</text>
<svg x="650" y="162" width="432" height="232" viewBox="-270 -710 54 29">
 <use href="#profile"/>
</svg>
<text class="mid" x="707" y="282">Guide</text>
<text class="light mid" x="984" y="270">Casting</text>
<text class="light mid note" x="984" y="298">Proxy gap {gap(proxy.front_m - front)}</text>
<text class="note" x="650" y="424">
 Front Y {front * 1000:.3f} · Rivet {lower.front_m * 1000:.3f}
 · Proxy {proxy.front_m * 1000:.3f}</text>

<text class="heading" x="650" y="482">Band at rear · 8×</text>
<text class="heading end" x="1082" y="482">{gap(rear_gap)} clearance</text>
<svg x="650" y="501" width="432" height="192" viewBox="216 -663 54 24">
 <use href="#profile"/>
</svg>
<text class="light mid" x="748" y="549">Casting</text>
<text class="light mid note" x="748" y="577">Proxy gap {gap(rear - proxy.rear_m)}</text>
<text class="mid" x="1010" y="563">Guide</text>
<text class="mid" x="866" y="668">Seat</text>
<text class="note" x="650" y="723">
 Proxy Y {proxy.rear_m * 1000:.3f}  ·  Band {band.rear_m * 1000:.3f}
 · Rear {rear * 1000:.3f}</text>
<path d="M36 753H1084" stroke="#aec3ce"/>
<text x="36" y="788">One static cut   /   Run check_receiver for whole-block fit.</text>
<text class="end" x="1082" y="788">
 Positive = clearance   ·   Negative = overlap (hatched)</text>
</svg>
"""


def write(source: Path, target: Path) -> None:
    """Draw one validated receiver layer without changing it or judging fit.

    Args:
        source: Static .usda file produced by the receiver example.
        target: New .svg file in an existing directory.

    Raises:
        ValueError: Wrong extension, unsupported design or invalid cut.
        OSError: Input read failed, target already exists or write failed.
        Tf.ErrorException: OpenUSD could not open the layer.
    """
    if source.suffix != ".usda" or target.suffix != ".svg":
        raise ValueError("Choose a receiver .usda and a new .svg file")
    svg = _svg(measure(source))
    with target.open("x", encoding="utf-8") as stream:
        stream.write(svg)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description=__doc__, epilog="Run check_receiver separately for whole-block fit."
    )
    parser.add_argument("source", type=Path, help="home or moved receiver .usda")
    parser.add_argument("target", type=Path, help="new .svg file")
    args = parser.parse_args()
    from pxr import Tf

    try:
        write(args.source, args.target)
    except (ValueError, OSError, Tf.ErrorException) as error:
        parser.exit(1, f"{error}\n")
    print("Section written. Run check_receiver for whole-block fit.")
