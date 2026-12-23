"""Draw a front elevation from the checked polygons of the saved placement bay."""

from __future__ import annotations

import math
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .check_bay import Bay


def _colour(name: str) -> str:
    """Use diagram colours to distinguish overlapping parts in projection."""
    if name.startswith(("Rivet", "PinCap", "Step0", "Step2", "Step4")):
        return "#cfebef"
    if name in ("Bow", "Collar", "Lug", "Step1", "Step3") or name.startswith("Mark"):
        return "#ee912d"
    if name in ("Left", "Right", "Rear"):
        return "#ab5924"
    return {
        "Line": "#c53d22",
        "Casting": "#087476",
        "Front": "#edb479",
        "Slab": "#a2b8c4",
        "Plate": "#142d41",
    }.get(name, "#345466")


def _profile(bay: Bay) -> str:
    """Project each polygon along +Y, preserving the opening of the hook."""
    shapes = []

    # Draw the nearest trim last. This order is specific to this front view.
    def front(path: str) -> float:
        return min(y for face in bay.faces_m[path] for _, y, _ in face)

    for path in sorted(bay.faces_m, key=front, reverse=True):
        faces = bay.faces_m[path]
        owner, name = path.replace("/Visual/", "/").split("/")[-2:]
        colour = _colour(name)
        shapes.append(f'<g id="{owner}-{name}" fill="{colour}" stroke="{colour}">')
        for face in faces:
            points = " ".join(f"{x * 1000:.4f},{-z * 1000:.4f}" for x, _, z in face)
            shapes.append(f'<polygon points="{points}"/>')
        shapes.append("</g>")
    for name, (x, _, z) in bay.landmarks_m.items():
        shapes.append(
            f'<circle id="{name}" cx="{x * 1000:.4f}" cy="{-z * 1000:.4f}" '
            'r="12" fill="white" stroke="#152f42" stroke-width="5"/>'
        )
    return "\n".join(shapes)


def _svg(bay: Bay) -> str:
    # The elevation uses drawing millimetres, with SVG Y pointing down.
    bottom = 916 - 360 * bay.load_bottom_m
    top = 916 - 360 * bay.guide_top_m
    gap = f"{bay.gap_m * 1000:.3f} mm"
    span = math.dist(bay.landmarks_m["Seat"], bay.landmarks_m["Eye"])
    width, depth = bay.opening_m
    labels = []
    for i, (name, (x, _, z)) in enumerate(bay.landmarks_m.items()):
        y = 916 - 360 * z
        end = 455 + 44 * i
        row = 485 + 41 * i
        labels.append(f"""
<path d="M{293 + 360 * x:.3f} {y:.3f}H{end}" stroke="#587883"/>
<text x="{end + 10}" y="{y + 6:.3f}">{name}</text>
<text x="757" y="{row}">{name}</text>
<text class="end" x="975" y="{row}">{x * 1000:.0f}</text>
<text class="end" x="1095" y="{row}">{z * 1000:.0f}</text>""")
    ruler_top = 916 - 360 * max(
        z for face in bay.faces_m["/Lift/Frame/Step4"] for _, _, z in face
    )
    ruler_base = 916 - 360 * min(
        z for face in bay.faces_m["/Lift/Frame/Step0"] for _, _, z in face
    )
    ticks = "".join(
        f'<path d="M78 {916 - 180 * i}h12" stroke="#597988"/>'
        f'<text class="end small" x="68" y="{922 - 180 * i}">{500 * i}</text>'
        for i in range(5)
    )
    return f"""<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="972"
 viewBox="0 0 1160 972" role="img" aria-labelledby="title" aria-describedby="details">
<title id="title">Placement bay r1 · suspended pose</title>
<desc id="details">Front elevation along +Y. Vertical gap {gap}.
The frame, scale and floor are visual references. Layer SHA-256 {bay.sha256}.</desc>
<style>
 text {{ font: 19px sans-serif; fill: #183649 }}
 .small {{ font-size: 16px }}
 .key {{ font-size: 16px; font-weight: bold; letter-spacing: 1.4px; fill: #396370 }}
 .large {{ font-size: 38px; font-weight: bold }}
 .teal {{ fill: #07696b }}
 .end {{ text-anchor: end }}
 .mid {{ text-anchor: middle }}
 .rule {{ stroke: #b6cbd1; fill: none }}
</style>
<rect width="1160" height="972" fill="#f8fafb"/>
<text class="large" x="40" y="60">Static placement bay</text>
<text x="42" y="95">Front elevation  ·  looking along +Y  ·  world dimensions in mm</text>
<text class="key end" x="1118" y="55">REVISION 1   /   SUSPENDED</text>
<text class="small end" x="1118" y="92">Layer SHA-256   {bay.sha256[:12]}…</text>
<path class="rule" d="M40 120H1120 M708 146V929 M84 157V916H665"/>
{ticks}
<text class="key" x="41" y="159">+Z</text>
<text class="key end" x="666" y="945">+X</text>
<path d="M283 911v10" stroke="#597988"/>
<text class="small mid" x="283" y="945">X = 0</text>
<g id="elevation" transform="translate(283 916) scale(.36)" stroke-linejoin="round">
{_profile(bay)}
</g>
<text class="small" style="fill:white" transform="translate(138 620) rotate(-90)">
 Procedural frame</text>
<text class="small mid" x="241" y="787">5 × 100</text>
<line id="scale" x1="182" y1="{ruler_top:.4f}" x2="182" y2="{ruler_base:.4f}"
 stroke="#375766"/>
<path d="M151 {ruler_top:.4f}H182 M151 {ruler_base:.4f}H182 M182 780H201"
 stroke="#375766" fill="none"/>
<text class="mid" x="438" y="790">Receiver</text>
<text class="mid" style="fill:white" x="438" y="670">Block r1</text>
<path d="M555 {bottom:.4f}H646 M579 {top:.4f}H646 M625 {bottom:.4f}V{top:.4f}"
 stroke="#07696b" stroke-width="2" fill="none"/>
<text class="mid teal" x="625" y="{bottom - 13:.2f}">{gap}</text>
<path d="M760 154H1117V344H760Z" fill="#e4f2f0"/>
<text class="key" x="782" y="190">VERTICAL GAP</text>
<text class="large teal" x="780" y="241">{gap}</text>
<text x="782" y="284">Load bottom</text>
<text class="end" x="1094" y="284">Z {bay.load_bottom_m * 1000:.3f}</text>
<text x="782" y="317">Highest guide</text>
<text class="end" x="1094" y="317">Z {bay.guide_top_m * 1000:.3f}</text>
<text class="key" x="757" y="426">LANDMARK</text>
<text class="key end" x="975" y="426">X</text>
<text class="key end" x="1095" y="426">Z</text>
<path class="rule" d="M757 444H1117 M757 592H1117 M757 719H1117"/>
{"".join(labels)}
<text x="757" y="637">Sling span</text>
<text class="end" x="1095" y="637">{span * 1000:.3f}</text>
<text x="757" y="683">Opening in plan</text>
<text class="end" x="1095" y="683">{width * 1000:.0f} × {depth * 1000:.0f}</text>
<text class="key" x="757" y="778">ONE STATIC POSE</text>
<text x="757" y="820">The gap compares two heights.</text>
<text x="757" y="853">Check seated fit separately.</text>
<text class="small" x="757" y="913">Visual frame and floor  ·  No motion test</text>
</svg>
"""


def write(source: Path, target: Path) -> None:
    """Draw a saved bay only after checking the complete layer.

    Args:
        source: Standalone bay .usda at the suspended pose.
        target: New .svg file in an existing directory.

    Raises:
        ValueError: Wrong extension or invalid bay.
        OSError: Read or write failed, or the target exists.
        Tf.ErrorException: OpenUSD could not read the layer.
    """
    from .check_bay import measure

    if target.suffix != ".svg":
        raise ValueError("Choose a new .svg file")
    drawing = _svg(measure(source))
    with target.open("x", encoding="utf-8") as stream:
        stream.write(drawing)
