"""Illustrate the reference geometry from the fit ledger."""

import json
import math
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.pdfgen.canvas import Canvas

out = Path(__file__).resolve().parents[2] / "docs/portal"
data = json.loads((out / "fit.json").read_text())
c = Canvas(str(out / "Patterns.pdf"), pagesize=(1100, 730))
c.setTitle("E40  |  Portal connections and mount patterns")
ink = "#132838"
teal = "#076e6b"
red = "#c04427"
grey = "#466174"


def label(x, y, s, n=13, color=ink, bold=False):
    c.setFillColor(HexColor(color))
    c.setFont("Helvetica-Bold" if bold else "Helvetica", n)
    c.drawString(x, y, s)


def rect(x, y, w, h, fill):
    c.setFillColor(HexColor(fill))
    c.rect(x, y, w, h, fill=1, stroke=0)


def page(title, i):
    rect(0, 646, 1100, 84, ink)
    label(34, 680, title, 28, "#ffffff", True)
    label(882, 683, "E40    /    STUDY     0" + str(i), 16, "#fabc57", True)
    rect(30, 52, 1040, 1, grey)
    label(32, 26, "CONCEPT ONLY    /    NOT FOR FABRICATION OR ERECTION", 13, red, True)
    label(694, 26, "Example dimensions in inches   /   Do not scale", 14, grey)


page("Steel portal   /   Eave assembly", 1)
c.drawImage(str(out / "Eave.jpg"), 32, 180, 522, 428)
c.drawImage(str(out / "Cleat.jpg"), 574, 248, 492, 369)
label(32, 148, "01    Bolted knee", 20, ink, True)
label(32, 118, "The tapered haunch meets a vertical column flange through", 15)
label(32, 97, "a 12-hole end plate. Internal stiffeners bridge the column web.", 15)
label(574, 215, "02    Pitched seat and removable cleat", 20, teal, True)
label(574, 184, "Four bolts pass through the matching plates at 90° to the seat.", 15)
label(574, 163, "The two open fin holes accept a separate connection.", 15)
label(574, 120, "40 ft between column grids     /     2 in rise per 12 in run", 15, ink, True)
label(574, 98, "16 ft to the top flange reference at the inside column face.", 15)
c.showPage()
page("Mounting patterns   /   Face views", 2)


def plate(x, y, w, h, k, holes, diameter, blocked=(), fill="#dfeaf0"):
    rect(x, y, k * w, k * h, fill)
    c.setStrokeColor(HexColor(ink))
    c.setLineWidth(1)
    c.rect(x, y, k * w, k * h)
    for i, (u, v) in enumerate(holes):
        a = x + k * u
        b = y + k * v
        r = k * diameter / 2
        c.setStrokeColor(HexColor(ink))
        c.setFillColor(HexColor("#ffffff"))
        c.circle(a, b, r, stroke=1, fill=1)
        c.setLineWidth(0.5)
        c.line(a - r - 3, b, a + r + 3, b)
        c.line(a, b - r - 3, a, b + r + 3)
        if i in blocked:
            c.setStrokeColor(HexColor(red))
            c.setLineWidth(1.8)
            c.circle(a, b, r + 4)
        c.setLineWidth(1)


for key, x, datum, h, prefix, title, desc in [
    ("knee", 42, 156, 40, "K", "Knee   /   12 holes", "6.50 gauge"),
    ("ridge", 310, 209.25, 192 + 229.25 / 6 - 209.25, "P", "Apex   /   8 holes", "6.00 gauge"),
]:
    label(x, 605, title, 19, ink, True)
    label(x, 581, f"12 x {h:.3f} x 0.75    /    {desc}", 12, grey)
    holes = [(u + 6, v - datum) for u, v in data[key]]
    blocked = {int(name[1:]) for name, *_ in data["oversize"] if name.startswith(prefix)}
    y = 550 - h * 10
    plate(x, y, 12, h, 10, holes, 0.9375, blocked)
    for u, v in holes[::2]:
        label(
            x + 137,
            y + v * 10 - 4,
            f"{v:.2f}",
            12,
            red if holes.index((u, v)) in blocked else ink,
            True,
        )
    label(x, y - 21, "Rows measured from bottom", 12, grey)
    label(x, y - 40, "Ø15/16 bore   /   7/8 shank", 13, ink, True)
label(310, 240, "Tool access", 17, red, True)
label(310, 215, "Circles mark blocked approaches", 13)
label(310, 197, "for a Ø3.5 x 8 cylinder.", 13)
label(310, 167, "Knee    /    nut side at both eaves", 13)
label(310, 147, "Apex    /    both sides of top row", 13)
label(310, 115, "Ø2.25 x 5 cleared all 64 sides.", 13, teal, True)
rect(550, 93, 1, 520, "#ccd6dc")
f = math.hypot(1, data["slope"])
label(578, 605, "Pitched seat   /   9.46°", 19, ink, True)
plate(
    579,
    415,
    22 * f,
    14,
    10,
    [((x + 12) * f, y + 7) for x, y in data["seat"]],
    0.8125,
    fill="#ffedbd",
)
label(579, 394, "LOW                                       HIGH", 11, grey, True)
for j, s in enumerate(
    [
        "True face, 22.304 x 14 x 0.5",
        "4 x Ø13/16 normal to face",
        "Along slope from low edge",
        f"{5.5 * f:.3f} and {17.5 * f:.3f}",
        "Across from side, 3.5 and 10.5",
        "Matching cleat sole, 16 x 12",
        "Centered on bolt group",
    ]
):
    label(825, 547 - 22 * j, s, 13, ink, j in (0, 3))
label(578, 342, "Column base   /   Plan", 19, ink, True)
plate(580, 107, 20, 20, 10, [(x + 14, y + 10) for x, y in data["feet"]], 1.25)
for j, s in enumerate(
    [
        "20 x 20 x 1 plate",
        "4 x Ø1.25 openings",
        "16 x 15 pattern",
        "2 and 18 from left edge",
        "2.5 and 17.5 from bottom",
        "Anchors omitted",
    ]
):
    label(825, 286 - 24 * j, s, 14, ink, j in (0, 2))
label(
    32,
    73,
    "Patterns are centered across plate widths. Red rings indicate access limits only. "
    "Strength, welds and installation tolerances remain unverified.",
    12,
    grey,
)
c.save()
