"""FreeCAD geometry for a portal-frame fit study. Design inputs in inches."""

import json
import math
import sys
from pathlib import Path

import FreeCAD as App
import Part

out = Path(sys.argv[1]).resolve()
out.mkdir(exist_ok=True, parents=True)
scratch = Path(sys.argv[2]).resolve()
scratch.mkdir(exist_ok=True, parents=True)
doc = App.newDocument("E40")
U = 25.4


def V(x, y, z):
    return App.Vector(x * U, y * U, z * U)


X = App.Vector(1, 0, 0)
Z = App.Vector(0, 0, 1)
s = 2 / 12
factor = math.hypot(1, s)
normal = App.Vector(-s / factor, 0, 1 / factor)


def top(x):
    return 192 + (x - 10) * s


def canopy(x):
    return 202 + (x - 10) * s


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox((x1 - x0) * U, (y1 - y0) * U, (z1 - z0) * U, V(x0, y0, z0))


def extrusion(vertices, vec):
    return Part.Face(Part.makePolygon(vertices + [vertices[0]])).extrude(vec)


def contour(xz, width, y=0):
    return extrusion([V(x, y - width / 2, z) for x, z in xz], V(0, width, 0))


def cyl(p, axis, r, length):
    return Part.makeCylinder(r * U, length * U, p, axis)


def hole(obj, p, axis, diam, depth):
    return obj.cut(cyl(p - axis * U, axis, diam / 2, depth + 2))


def hexagon(x, y, z, af, h):
    return extrusion(
        [
            V(
                x,
                y + af / math.sqrt(3) * math.cos(i * math.pi / 3),
                z + af / math.sqrt(3) * math.sin(i * math.pi / 3),
            )
            for i in range(6)
        ],
        V(h, 0, 0),
    )


pieces = []


def add(group, name, kind, shape):
    assert shape.isValid() and len(shape.Solids) == 1 and shape.Volume > 0, name
    pieces.append((group, name, kind, shape))


def pairs(gauge, levels):
    return [(y, z) for z in levels for y in (-gauge / 2, gauge / 2)]


knee = pairs(6.5, [158, 165, 172, 182, 188, 194.5])
ridge = pairs(6, [212.5, 219.5, 223, 227])
feet = [(x, y) for x in (-12, 4) for y in (-7.5, 7.5)]
seat = [(x, y) for x in (-6.5, 5.5) for y in (-3.5, 3.5)]


def drill(shape, x, grid):
    for y, z in grid:
        shape = hole(shape, V(x, y, z), X, 0.9375, 0.75)
    return shape


# Left column. The inner flange transitions to vertical below the joint.
base = box(-14, 6, -10, 10, 0, 1)
for x, y in feet:
    base = hole(base, V(x, y, 0), Z, 1.25, 1)
add("C", "Foot", "sole", base)
add(
    "C",
    "Outer flange",
    "column",
    contour([(-10, 1), (-9.375, 1), (-9.375, canopy(-9.375)), (-10, canopy(-10))], 10),
)
add("C", "Taper flange", "column", contour([(1.25, 1), (2, 1), (10, 150), (9.25, 150)], 12))
face = contour([(9.25, 150), (10, 150), (10, canopy(10)), (9.25, canopy(9.25))], 12)
add("C", "Drilled column face", "face", drill(face, 9.25, knee))
add(
    "C",
    "Taper web",
    "columnweb",
    contour(
        [(-9.375, 1), (1.25, 1), (9.25, 150), (9.25, canopy(9.25)), (-9.375, canopy(-9.375))], 0.375
    ),
)
for h in (160.25, 191.75):
    for y in (-5, 0.1875):
        add("C", "Knee stiffener", "rib", box(-9.375, 9.25, y, y + 4.8125, h - 0.25, h + 0.25))
seat_plate = extrusion(
    [V(x, y, canopy(x)) for x, y in [(-12, -7), (10, -7), (10, 7), (-12, 7)]], normal * (0.5 * U)
)
for x, y in seat:
    seat_plate = hole(seat_plate, V(x, y, canopy(x)), normal, 0.8125, 0.5)
add("C", "Pitched eave seat", "seat", seat_plate)

# The haunch is integral to the built-up web. Both flange bands meet on vertical miters.
a, b, c = 10.75, 76.75, 239.25
bottom = [(a, 160), (b, top(b) - 18), (c, top(c) - 14)]
inside = []
for (x, z), (xx, zz) in zip(bottom, bottom[1:]):
    t = 0.625 * math.hypot(1, (zz - z) / (xx - x))
    inside.append(((x, z + t), (xx, zz + t)))
add(
    "R",
    "Rafter flange",
    "flange",
    contour(
        [(a, top(a)), (c, top(c)), (c, top(c) - 0.625 * factor), (a, top(a) - 0.625 * factor)], 10
    ),
)
for j, label in enumerate(["Haunch flange", "Lower flange"]):
    add("R", label, "flange", contour([*bottom[j : j + 2], *reversed(inside[j])], 10))
add(
    "R",
    "Haunched web",
    "web",
    contour(
        [*inside[0], *inside[1], (c, top(c) - 0.625 * factor), (a, top(a) - 0.625 * factor)], 0.3125
    ),
)
add("R", "Knee end plate", "plate", drill(box(10, a, -6, 6, 156, 196), 10, knee))
add("R", "Apex end plate", "plate", drill(box(c, 240, -6, 6, 209.25, top(c)), c, ridge))
for y in (-4.875, 0.15625):
    x = b + 0.4
    slope = (bottom[2][1] - bottom[1][1]) / (c - b)
    lo = inside[1][0][1] + (x - b) * slope
    hi = top(x) - 0.625 * factor
    add(
        "R",
        "Haunch transition rib",
        "rib",
        contour(
            [(x, lo), (x + 0.375, lo + 0.375 * slope), (x + 0.375, hi + 0.375 * s), (x, hi)],
            4.71875,
            y + 4.71875 / 2,
        ),
    )

steel = list(pieces)
for _, _, _, shape in steel:
    assert shape.isValid()
for group, name, kind, shape in steel:
    add(group + "2", name, kind, shape.mirror(V(240, 0, 0), X))
fast = []


def bolt(g, x, grid):
    for k, (y, z) in enumerate(grid):
        prefix = f"{g}{k:02d}"
        shaft = cyl(V(x - 0.125, y, z), X, 0.4375, 3.0)
        head = hexagon(x - 0.715, y, z, 1.4375, 0.59)
        shapes = [("Bolt", head.fuse(shaft))]
        for label, dx in [("Head washer", -0.125), ("Nut washer", 1.5)]:
            shapes.append(
                (
                    label,
                    hole(
                        cyl(V(x + dx, y, z), X, 0.9375, 0.125), V(x + dx, y, z), X, 0.96875, 0.125
                    ),
                )
            )
        shapes.append(
            (
                "Nut",
                hole(hexagon(x + 1.625, y, z, 1.4375, 0.875), V(x + 1.625, y, z), X, 0.875, 0.875),
            )
        )
        for label, sh in shapes:
            if g == "F":
                sh = sh.mirror(V(240, 0, 0), X)
            add(prefix, label, "zinc" if "washer" not in label else "washer", sh)
        fast.append(dict(id=prefix, y=y, z=z, x=x if g != "F" else 480 - x))


bolt("K", 9.25, knee)
bolt("F", 9.25, knee)
bolt("P", c, ridge)
print("Solids", len(pieces), flush=True)


def overlap(a, b):
    if not a.BoundBox.intersect(b.BoundBox):
        return 0
    return a.common(b).Volume


# Solid interference, coaxial shaft fit and cylindrical tool sweeps.
clashes = []
for i, (g, n, kind, shape) in enumerate(pieces):
    for gg, nn, _, other in pieces[:i]:
        if g[0] in "KFP" and gg[0] in "KFP" and g != gg:
            continue
        v = overlap(shape, other)
        if v > 0.001:
            clashes.append((g, n, gg, nn, v))
print("Clashes", clashes[:12], flush=True)


def access(radius, reach):
    conflicts = []
    for item in fast:
        name = item["id"]
        x, y, z = item["x"], item["y"], item["z"]
        sign = -1 if name.startswith("F") else 1
        for end, start, sense in (("head", -0.125, -1), ("nut", 1.625, 1)):
            tool = cyl(V(x + sign * start, y, z), X * (sign * sense), radius, reach)
            for g, n, k, other in pieces:
                if g == name:
                    continue
                if overlap(tool, other) > 0.001:
                    conflicts.append((name, end, g, n))
    return conflicts


conflicts = access(1.125, 5)
wide = access(1.75, 8)
print("tool", conflicts, "oversize", len(wide), wide[:3], flush=True)
assert not clashes and not conflicts
for item in fast:
    sign = -1 if item["id"][0] == "F" else 1
    pin = cyl(V(item["x"] - sign * 3, item["y"], item["z"]), X * sign, 0.4375, 8)
    assert not any(overlap(pin, ob) > 0.001 for *_, ob in pieces[: 2 * len(steel)])
for x, y in seat:
    pin = cyl(V(x, y, canopy(x)) - normal * U * 3, normal, 0.375, 6)
    assert not any(overlap(pin, ob) > 0.001 for *_, ob in pieces)
for x, y in feet:
    pin = cyl(V(x, y, -1), Z, 0.5, 6)
    assert not any(overlap(pin, ob) > 0.001 for *_, ob in pieces)
meshes = []
objects = []
for i, (g, n, k, sh) in enumerate(pieces):
    ob = doc.addObject("Part::Feature", "Steel")
    ob.Label = f"{g} {n} {i:03}"
    ob.Shape = sh
    objects.append(ob)
    verts, faces = sh.tessellate(0.5)
    meshes.append(
        [g, n, k, [[round(v.x / U, 6), round(v.y / U, 6), round(v.z / U, 6)] for v in verts], faces]
    )
doc.recompute()
doc.saveAs(str(out / "E40.FCStd"))
Part.export(objects, str(out / "E40.step"))
path = out / "E40.step"
path.write_bytes(b"\n".join(row.rstrip() for row in path.read_bytes().split(b"\n")))
re = Part.read(str(out / "E40.step"))
assert len(re.Solids) == len(pieces) and re.isValid()
info = dict(
    knee=knee,
    ridge=ridge,
    seat=seat,
    feet=feet,
    slope=s,
    solids=len(pieces),
    fasteners=fast,
    interference=clashes,
    tool=conflicts,
    oversize=wide,
)
(out / "fit.json").write_text(json.dumps(info, indent=2) + "\n")
(scratch / "meshes.json").write_text(json.dumps(meshes))
print("Verified", len(re.Solids), flush=True)

# Isolate one eave with detachable fin cleat and normal-axis hardware.
joint = [p for p in pieces if p[0] == "C" and p[1] != "Foot" or p[0] == "R" or p[0].startswith("K")]
pieces = []
tangent = App.Vector(1 / factor, 0, s / factor)
Y = App.Vector(0, 1, 0)
origin = V(-0.5, 0, canopy(-0.5))


def loc(u, v, w):
    return origin + tangent * (u * U) + Y * (v * U) + normal * (w * U)


foot = extrusion(
    [loc(u, v, 0.5) for u, v in ((-8, -6), (8, -6), (8, 6), (-8, 6))], normal * (0.5 * U)
)
fin = extrusion(
    [loc(-0.1875, v, w) for v, w in ((-6, 1), (6, 1), (6, 8), (5, 9), (-5, 9), (-6, 8))],
    tangent * (0.375 * U),
)
for v in (-3.5, 3.5):
    fin = hole(fin, loc(-0.1875, v, 5), tangent, 0.8125, 0.375)
for x, y in seat:
    foot = hole(foot, V(x, y, canopy(x)), normal, 0.8125, 1)
add("M", "Cleat sole", "mount", foot)
add("M", "Fin", "mount", fin)


def cap(p, height):
    vs = [
        p
        + (tangent * math.cos(i * math.pi / 3) + Y * math.sin(i * math.pi / 3))
        * (1.25 * U / math.sqrt(3))
        for i in range(6)
    ]
    return extrusion(vs, normal * (U * height))


for i, (x, y) in enumerate(seat):
    group = f"B{i}"
    p = V(x, y, canopy(x))

    def at(h):
        return p + normal * (h * U)

    add(group, "Bolt", "zinc", cap(at(-0.625), 0.5).fuse(cyl(at(-0.125), normal, 0.375, 2.5)))
    for h in (-0.125, 1):
        add(
            group,
            "Washer",
            "washer",
            hole(cyl(at(h), normal, 0.8125, 0.125), at(h), normal, 0.8125, 0.125),
        )
    add(group, "Nut", "zinc", hole(cap(at(1.125), 0.75), at(1.125), normal, 0.75, 0.75))
    for h, d in ((-0.125, -1), (1.125, 1)):
        probe = cyl(at(h), normal * d, 1.125, 5)
        assert all(overlap(probe, other) < 0.001 for g, _, _, other in joint + pieces if g != group)
for i, (_, _, _, shape) in enumerate(pieces):
    assert all(overlap(shape, other) < 0.001 for *_, other in joint + pieces[:i])
clip = box(-16, 38, -12, 12, 145, 216)
detail = App.newDocument("Cleat")
solids = []
for i, (g, n, k, sh) in enumerate(joint + pieces):
    sh = sh.common(clip)
    if sh.Volume < 0.001:
        continue
    ob = detail.addObject("Part::Feature", "Detail")
    ob.Shape = sh
    ob.Label = f"{g} {n} {i:03}"
    solids.append(ob)
    if g[0] in "MB":
        verts, faces = sh.tessellate(0.5)
        meshes.append([g, n, k, [[v.x / U, v.y / U, v.z / U] for v in verts], faces])
detail.recompute()
path = out / "Cleat.step"
Part.export(solids, str(path))
path.write_bytes(b"\n".join(row.rstrip() for row in path.read_bytes().split(b"\n")))
loaded = Part.read(str(path))
assert loaded.isValid() and len(loaded.Solids) == len(solids)
(scratch / "detail.json").write_text(json.dumps(meshes))
print("Detail", len(solids))
