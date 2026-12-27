"""Build the D310 concept in FreeCAD. Units are millimeters."""

import csv
import math
import sys
from pathlib import Path

import FreeCAD as App
import Part

V = App.Vector
doc = App.newDocument("D310")
out = Path(sys.argv[1])
out.mkdir(exist_ok=True, parents=True)
parts = []
bom = {}


def add(label, shape, detail):
    if len(shape.Solids) != 1 or not shape.isValid() or shape.Volume <= 0:
        raise ValueError(label)
    o = doc.addObject("Part::Feature", "Part")
    o.Label = f"{len(parts) + 1:02d}  {label}"
    o.Shape = shape
    parts.append(o)
    bom[label, detail] = bom.get((label, detail), 0) + 1


def box(x, y, z, w, d, h):
    return Part.makeBox(w, d, h, V(x - w / 2, y - d / 2, z))


def bore(x, y, z, r, h):
    return Part.makeCylinder(r, h, V(x, y, z))


def axle(x, y, z, r, length):
    return Part.makeCylinder(r, length, V(x, y - length / 2, z), V(0, 1, 0))


for x in [-100, 100]:
    rail = box(x, 0, 0, 50, 310, 50).cut(box(x, 0, 2.5, 45, 312, 45))
    rail = rail.cut(bore(x, -85, 45, 10, 7))
    add("Side rail", rail, "50 x 50 x 2.5 square tube, L310, one insert bore")
    add(
        "Threaded boss",
        bore(x, -85, 30, 10, 20).cut(bore(x, -85, 29, 6, 22)),
        "M12 x 1.75 envelope, OD20 x 20",
    )
    for y in [-113, 113]:
        plate = box(x, y, -8, 46, 46, 8)
        for s in [-1, 1]:
            cheek = box(x, y + 16 * s, -51, 28, 4, 43).cut(axle(x, y + 16 * s, -44, 4, 6))
            plate = plate.fuse(cheek)
        add("Fixed wheel bracket", plate, "46 x 46 flange, 28 clear between cheeks")
        add(
            "Wheel tread",
            axle(x, y, -44, 32, 22).cut(axle(x, y, -44, 23, 26)),
            "64 OD x 22 tread on 46 OD hub",
        )
        add(
            "Wheel hub",
            axle(x, y, -44, 23, 26).cut(axle(x, y, -44, 4.15, 30)),
            "46 OD x 26, bore 8.3",
        )
        add("Axle", axle(x, y, -44, 4, 40), "8 x 40 pin, retention details omitted")

add("Welded rear stop", box(0, 85, 50, 280, 40, 8), "280 x 40 x 8 plate from 400 blank")
front = box(0, -85, 50, 280, 40, 40).cut(box(0, -85, 52, 284, 36, 36))
for x in [-100, 100]:
    front = front.cut(bore(x, -85, 49, 9, 42))
    add(
        "Crush sleeve",
        bore(x, -85, 50, 9, 40).cut(bore(x, -85, 49, 6.75, 42)),
        "18 OD x 13.5 ID x 40",
    )
    add("Washer", bore(x, -85, 90, 15, 3).cut(bore(x, -85, 89, 6.5, 5)), "30 OD x 13 ID x 3")
    pts = [
        V(
            x + 19 / math.sqrt(3) * math.cos(i * math.pi / 3),
            -85 + 19 / math.sqrt(3) * math.sin(i * math.pi / 3),
            93,
        )
        for i in range(6)
    ]
    head = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, 7.5))
    add(
        "Captive screw",
        head.fuse(bore(x, -85, 35, 6, 58)),
        "M12 x 1.75, 19 AF, 58 modeled under head, retention omitted",
    )
add("Removable front stop", front, "40 x 40 x 2 tube, L280, two sleeve bores")
bin_shape = (
    box(0, 0, 50, 240, 118, 92).fuse(box(0, 0, 138, 244, 126, 8)).cut(box(0, 0, 58, 232, 110, 100))
)
for y in [-57, 57]:
    bin_shape = bin_shape.cut(box(0, y, 109, 60, 10, 16))
add("Lift-out bin", bin_shape, "240 x 118 footprint, 244 x 126 rim, 96 high")
doc.recompute()
for i, a in enumerate(parts):
    for b in parts[:i]:
        if a.Shape.BoundBox.intersect(b.Shape.BoundBox):
            v = a.Shape.common(b.Shape).Volume
            if v > 0.001:
                raise ValueError((a.Label, b.Label, v))
doc.saveAs(str(out / "D310.FCStd"))
Part.export(parts, str(out / "D310.step"))
step = out / "D310.step"
step.write_bytes(b"\n".join(line.rstrip() for line in step.read_bytes().split(b"\n")))
reloaded = Part.read(str(out / "D310.step"))
assert reloaded.isValid() and len(reloaded.Solids) == len(parts)
with (out / "D310-bom.csv").open("w", newline="") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(["Item", "Quantity", "Nominal geometry in mm"])
    for (label, detail), count in bom.items():
        writer.writerow([label, count, detail])
print(len(parts), reloaded.BoundBox)
