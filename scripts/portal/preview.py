"""Render measured portal solids, exploded views and a conceptual shop sequence."""

import ctypes as ct
import json
import math
import sys
from functools import lru_cache
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs/portal"
TMP = Path(sys.argv[1])
lib = ct.CDLL(str(TMP / "shader.so"))
P = ct.c_void_p
lib.paint.argtypes = [P, ct.c_int, P, ct.c_int, P, P, ct.c_float, *[ct.c_int] * 4, P]
lib.paint.restype = None
parts = [
    (g, name, k, np.array(v, np.float32), np.array(f, np.int32))
    for g, name, k, v, f in json.loads((TMP / "meshes.json").read_text())
]
info = json.loads((OUT / "fit.json").read_text())
colors = dict(
    sole=0x586E7C,
    column=0x45627A,
    columnweb=0x55778C,
    face=0x436580,
    rib=0x7390A1,
    seat=0xE59A36,
    flange=0x9C442E,
    web=0xAF5035,
    plate=0xD06C39,
    zinc=0x1C7CCD0,
    washer=0x185919D,
)
steel = 0x193A2AE
dark = 0x283848
gold = 0xF6A727
grey = 0x999B98


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def unit(p):
    return np.array(p) / np.linalg.norm(p)


class Scene:
    def __init__(self):
        self.v = []
        self.f = []
        self.c = []
        self.n = 0

    def add(self, v, f, c):
        self.v.append(v)
        self.f.append(f + self.n)
        self.n += len(v)
        self.c.append(np.full(len(f), c, np.uint32))

    def box(self, center, dims, col, rot=None):
        v = boxv * dims
        self.add((v if rot is None else v @ rot.T) + center, boxf, col)

    def rod(self, a, b, r, col, sides=16, angle=0):
        n = unit(np.subtract(b, a))
        x = unit(np.cross(n, [0, 0, 1] if abs(n[2]) < 0.95 else [1, 0, 0]))
        y = np.cross(n, x)
        cs, sn, f = ring(sides, angle)
        xyz = r * (cs * x + sn * y)
        self.add(np.vstack([xyz + a, xyz + b]), f, col)

    def render(self, eye, target, width, w=960, h=600, samples=2, ao=2, axis=(0, 0, 1)):
        v = np.ascontiguousarray(np.concatenate(self.v), dtype=np.float32)
        f = np.ascontiguousarray(np.concatenate(self.f), dtype=np.int32)
        c = np.concatenate(self.c)
        camera = np.array([eye, target, axis], np.float32)
        pic = np.empty((h, w, 3), np.uint8)
        lib.paint(
            v.ctypes.data,
            len(v),
            f.ctypes.data,
            len(f),
            c.ctypes.data,
            camera.ctypes.data,
            width,
            w,
            h,
            samples,
            ao,
            pic.ctypes.data,
        )
        return Image.fromarray(pic)


boxv = np.array([[i, j, k] for i in (-0.5, 0.5) for j in (-0.5, 0.5) for k in (-0.5, 0.5)])
boxf = np.array(
    [
        [a, b, c]
        for a, b, c, d in [
            (0, 1, 3, 2),
            (4, 6, 7, 5),
            (0, 4, 5, 1),
            (2, 3, 7, 6),
            (0, 2, 6, 4),
            (1, 5, 7, 3),
        ]
        for a, b, c in [(a, b, c), (a, c, d)]
    ],
    np.int32,
)


@lru_cache(None)
def ring(n, angle):
    t = (np.arange(n) * math.tau / n + angle)[:, None]
    f = []
    for i in range(n):
        j = (i + 1) % n
        f.extend([[i, j, i + n], [i + n, j, j + n]])
    for i in range(1, n - 1):
        f.extend([[0, i + 1, i], [n, n + i, n + i + 1]])
    return np.cos(t), np.sin(t), np.array(f, np.int32)


def grade(s):
    s.box([240, 360, -7], [590, 810, 14], grey)
    s.box([0, 0, -34], [20000, 20000, 52], 0x827E77)


def frame(s, gap=0, withdraw=0, spin=0, context=False, fast=True):
    for g, name, k, v, f in parts:
        shift = 0.0
        if g in ("R", "R2"):
            shift = gap * (1 if g == "R" else -1)
        if g[0] in "KFP":
            if not fast:
                continue
            if g[0] == "K":
                shift = -withdraw if name in ("Head washer", "Bolt") else gap + withdraw
                if name == "Nut" and spin:
                    pt = v.mean(0)
                    pt[1:] = info["knee"][int(g[1:])]
                    v = (v - pt) @ rot_x(spin).T + pt
        if not context and g not in ("C", "R") and not g.startswith("K"):
            continue
        s.add(v + [shift, 0, 0], f, colors[k])
    if context:
        for i in range(1, 5):
            for g, name, k, v, f in parts[:36]:
                s.add(v + [0, 180 * i, 0], f, colors[k])
        for side in (1, -1):
            for x in [-1, 47, 94, 141, 188, 234]:
                z = 192 + (x - 10) / 6 + 5.4
                if x == -1:
                    z = 192 + (x - 10) / 6 + 12.65
                s.box(
                    [x if side == 1 else 480 - x, 360, z],
                    [3.2, 730, 4 if x == -1 else 10.1],
                    steel,
                    rot_y(-side * math.atan(1 / 6)),
                )
        for y in range(0, 721, 180):
            for x in (0, 480):
                s.box([x - 4 if x == 0 else x + 4, y, -1], [37, 34, 1.96], 0x7C8489)


def hero():
    s = Scene()
    grade(s)
    frame(s)
    return s.render((75, -94, 210), (9, 0, 177), 95, 1200, 860, 4, 6)


if __name__ == "__main__" and sys.argv[2] == "test":
    hero().save(TMP / "hero.png")


def ease(t):
    t = np.clip(t, 0, 1)
    return t * t * (3 - 2 * t)


def shop(s):
    s.box([0, 0, -39], [2400, 2200, 6], grey)
    for y in (-56, 56):
        s.box([0, y, -35.96], [1300, 3, 0.05], gold)
    for x in range(-240, 480, 40):
        s.box([x, 96, -19], [26, 22, 34], 0x35495A)
        s.box([x, 96, -1], [28, 24, 3], steel)


def drill(s, t):
    shop(s)
    for z in [-9, 9]:
        s.box([0, z, -4], [76, 5, 7], dark)
        s.box([0, z, 0.05], [76, 1.8, 0.3], steel)
        for x in [-17, -10, 3, 14]:
            s.box([x, z * 0.59, -1.1], [2, 3, 2.2], steel)
        for x in [-15, 0, 15]:
            y = z * 0.694
            s.box([x, y, 1.13], [1.45, 3.4, 0.74], gold)
            s.rod([x, z * 0.774, 1.46], [x, z * 0.774, 1.87], 0.49, dark, 6)
    for x in range(-32, 35, 8):
        s.rod([x, -6, -3], [x, 6, -3], 1.7, steel, 24)
        for y in [-9, 9]:
            s.box([x, y, -21], [3, 4, 29], dark)
    pts = [v for g, n, k, v, f in parts if n == "Knee end plate" and g == "R"][0]
    face = next(f for g, n, k, v, f in parts if n == "Knee end plate" and g == "R")
    s.add(np.column_stack([pts[:, 2] - 176, -pts[:, 1], pts[:, 0] - 10]), face, 0x18E99A2)
    rows = np.array(info["knee"])[::2, 1] - 176
    k = min(5, int(t * 6))
    u = t * 6 - k
    x = rows[k] + (rows[min(k + 1, 5)] - rows[k]) * ease((u - 0.72) / 0.28)
    z = 2.4 - 2.72 * (ease(u / 0.42) - ease((u - 0.48) / 0.24))
    for y in [-3.25, 3.25]:
        for j in range(k, 6):
            h = min(0.75, z) if j == k and u < 0.46 else (0.75 if j > k else 0)
            if h > 0:
                s.rod([rows[j], y, 0], [rows[j], y, h], 0.469, 0x18E99A2, 32)
        for a, b, r, c in [
            (0, 3.8, 0.466, 0x1485562),
            (3.8, 4.3, 0.69, steel),
            (4.3, 6, 1.07, dark),
            (6, 7, 1.24, steel),
            (7, 13, 1.56, 0x2F6877),
            (13, 14, 1.7, dark),
        ]:
            s.rod([x, y, z + a], [x, y, z + b], r, c, 24)
        for f in range(2):
            for segment in range(16):

                def spiral(m):
                    ang = m * 0.52 + k * 2 + u * 24 + math.pi * f
                    return [x + 0.426 * math.cos(ang), y + 0.426 * math.sin(ang), z + 0.19 * m]

                s.rod(spiral(segment), spiral(segment + 1), 0.055, steel, 6)
    s.box([x, 0, z + 13], [5, 12, 4.5], gold)
    s.box([x, 0, 18], [5, 33, 4], dark)
    for y in [-14, 14]:
        s.box([x, y, 6], [4, 3, 26], 0x346173)
        s.box([0, y, -7], [82, 3, 2], steel)
    return ([x - 12, -25, 19], [x * 0.9, 0, 1.5], 36 + 12 * math.cos(math.pi * t) ** 2)


def weld(s, t):
    shop(s)
    for x in range(0, 264, 8):
        s.rod([x, -68, -7.5], [x, 23, -7.5], 1.45, steel, 20)
    for y in [-68, 23]:
        s.box([120, y, -11], [284, 4, 8], dark)
        for x in range(0, 265, 32):
            s.box([x, y, -25], [4, 4, 22], dark)
    for g, n, k, v, f in parts:
        if g == "R":
            s.add(
                np.column_stack([v[:, 0], 176 - v[:, 2], v[:, 1]]),
                f,
                0x17E8D9A if k != "plate" else 0x1556A7B,
            )
    x = 15 + 57 * t

    def path(x):
        return 16 - (x - 10.75) * (192 + 66.75 / 6 - 18 - 160) / 66 - 0.68

    y = path(x) - 0.22
    s.rod([11, path(11) - 0.10, 0.19], [x, y + 0.12, 0.19], 0.16, 0x1D0D1C8, 12)
    for yy in [-72, 27]:
        s.box([x, yy, 9], [4, 4, 51], 0x235168)
        s.box([134, yy, -18], [292, 4, 4], steel)
    s.box([x, -22, 33], [6, 108, 5], gold)
    s.box([x, y - 8, 25], [6, 6, 14], dark)
    s.rod([x, y - 8, 20], [x, y - 8, 10], 1.24, steel, 20)
    s.rod([x, y - 8, 10], [x, y - 6, 6], 0.73, steel)
    s.rod([x, y - 6, 6], [x, y - 3, 3], 0.94, dark)
    s.rod([x, y - 3, 3], [x, y - 0.8, 1], 0.7, 0x1C87C49)
    s.rod([x, y - 0.8, 1], [x, y, 0.21], 0.06, steel)
    return ([x - 25, y - 19, 26], [x, y, 0.25], 53 + 44 * (1 - t) ** 2)


def shot(j, t):
    s = Scene()
    if j == 0:
        grade(s)
        frame(s, context=True)
        return s, ([660 - 180 * t, -615, 390], [235, 152, 121], 1030 - 235 * t)
    if j == 1:
        return s, drill(s, t)
    if j == 2:
        return s, weld(s, t)
    if j == 3:
        grade(s)
        frame(s, 12 * (1 - ease(t)), fast=False)
        return s, ([79, -105, 243], [10, 0, 183], 98 - 18 * t)
    if j == 4:
        grade(s)
        frame(s, withdraw=4.2 * (1 - ease(t)), spin=math.tau * 3 * ease(t))
        return s, ([48, -53, 199 - 16 * t], [10, 0, 177], 92)
    if j == 5:
        grade(s)
        frame(s)
        return s, ([-14 + 48 * t, -42, 257], [0, 0, 199], 48)
    grade(s)
    frame(s, context=True)
    return s, ([226 + 68 * t, -792, 193 + 60 * t], [240, 30, 121], 740)


def caption(im, j, t):
    names = [
        "Portal frame",
        "End plate  /  Twin-spindle drilling",
        "Rafter  /  Web-to-flange pass",
        "Eave  /  Fit to column",
        "Knee  /  Bolt fit-up",
        "Eave seat  /  Mounting face",
        "Frame  /  Four bays",
    ]
    notes = [
        "40 ft span    •    2:12 pitch",
        "12 through-holes",
        "Tapered haunch",
        "Vertical end plate",
        "Six pairs",
        "Four inclined bores",
        "15 ft spacing",
    ]
    dr = ImageDraw.Draw(im)

    def font(n):
        return ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", n)

    w, h = im.size
    dr.rectangle((0, 0, w, 39), fill="#101e2b")
    dr.text((18, 10), "E40    /    STRUCTURAL STEEL", fill="#ffc165", font=font(15))
    dr.text(
        (w - 18, 10), "CONCEPT    •    GEOMETRY ONLY", fill="#c1d4df", font=font(14), anchor="ra"
    )
    dr.rectangle((0, h - 54, w, h), fill="#101e2b")
    dr.text((18, h - 40), names[j], fill="white", font=font(18))
    dr.text((w - 18, h - 39), notes[j], fill="#8cdecc", font=font(16), anchor="ra")
    if j == 2:
        rng = np.random.default_rng(int(t * 1000))
        x, y = w // 2, h // 2
        for _ in range(21):
            a = rng.random() * math.tau
            r = rng.uniform(5, 49)
            dx, dy = math.cos(a) * r, math.sin(a) * r
            dr.line((x + dx * 0.65, y + dy * 0.65, x + dx, y + dy), fill="#ffd497")
        for r, c in [(9, "#6999da"), (7, "#a9dcf5"), (5, "#ffffff")]:
            dr.ellipse((x - r, y - r, x + r, y + r), fill=c)
    return im


if __name__ == "__main__" and sys.argv[2] in ("samples", "movie"):
    sample = sys.argv[2] == "samples"
    with imageio.get_writer(
        TMP / "sample.mp4" if sample else OUT / "E40.mp4",
        fps=20,
        codec="libx264",
        quality=7,
        macro_block_size=None,
        output_params=["-threads", "2", "-movflags", "+faststart"],
    ) as wr:
        for j, n in enumerate([52, 100, 64, 65, 64, 56, 46]):
            for t in [0.4] if sample else np.linspace(0, 1, n):
                sc, view = shot(j, t)
                pic = caption(sc.render(*view, w=896, h=560, samples=2, ao=2), j, t)
                if sample:
                    pic.save(TMP / f"{j}.jpg", quality=94)
                wr.append_data(np.asarray(pic))
            print(j, flush=True)
if __name__ == "__main__" and sys.argv[2] == "still":
    sc, _ = shot(5, 0.5)
    sc.render([76, -96, 251], [10, 0, 178], 87, w=1440, h=1180, samples=10, ao=6).save(
        OUT / "Eave.jpg", quality=95
    )
if __name__ == "__main__" and sys.argv[2] == "detail":
    parts = [
        (g, name, k, np.array(v, np.float32), np.array(f, np.int32))
        for g, name, k, v, f in json.loads((TMP / "detail.json").read_text())
    ]
    colors["mount"] = 0x277976

    def mounted(t):
        sc, _ = shot(5, t)
        for g, n, k, v, f in parts:
            if g[0] in "BM":
                distance = 5 * (1 - ease(t / 0.48))
                if g[0] == "B":
                    distance = (
                        8
                        if n == "Nut"
                        or (
                            n == "Washer"
                            and v[:, 2].mean() > 192 + (v[:, 0].mean() - 10) / 6 + 10.5
                        )
                        else -4
                    ) * (1 - ease((t - 0.48) / 0.42))
                sc.add(v + unit([-1, 0, 6]) * distance, f, colors[k])
        return sc, ([37 + 13 * t, -46, 240], [0, 0, 204], 50 - 7 * t)

    sc, view = mounted(1)
    sc.render(*view, w=1320, h=990, samples=7, ao=5).save(OUT / "Cleat.jpg", quality=95)
    with imageio.get_writer(
        TMP / "mount.mp4", fps=20, codec="libx264", quality=7, macro_block_size=None
    ) as wr:
        for t in np.linspace(0, 1, 78):
            sc, view = mounted(t)
            im = caption(sc.render(*view, w=896, h=560, samples=2, ao=2), 5, t)
            dr = ImageDraw.Draw(im)
            dr.rectangle((0, 506, 896, 560), fill="#101e2b")
            dr.text(
                (18, 520),
                "Eave  /  Removable cleat",
                fill="white",
                font=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 18),
            )
            dr.text(
                (878, 521),
                "Four seat bolts",
                fill="#8cdecc",
                font=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 16),
                anchor="ra",
            )
            wr.append_data(np.asarray(im))
