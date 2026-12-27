"""Full-scale first bay of the E40 portal building, with a stand-in truck crane.

Steel dimensions follow the E40 fit study (inches, frame plane XZ, column gridlines 480 in
apart). World coordinates are metres: X spans the building, Y runs along it, the slab is z=0.
Every part body keeps its installed axes, so an installed part has identity rotation.
"""

# ruff: noqa: E501  (MJCF attribute lines read better unwrapped)

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

IN = 0.0254
DENSITY = 7850.0
BAY = 180 * IN
HALF_SPAN = 240 * IN
KNEE_GAP = 0.0015
APEX_GAP = 0.001
SLOPE = 2 / 12
PITCH = math.atan(SLOPE)

# Crane layout.
PEDESTAL = np.array([0.0, 10.5])
PIVOT_Z = 2.8
BOOM_MIN, SECTION_STROKE = 5.4, 4.2
MAST = 1.8
BAR_DROP, HEAD = 0.45, 0.50
JAW_OPEN_DROP = 0.060
OUTRIGGERS = ((-2.7, 9.7), (2.7, 9.7), (2.7, 15.2), (-2.7, 15.2))
STAND_Y = 5.5
STAND_DROP = 156 * IN - 0.6

# Erected joints: bolts used as constraint points (the outer rows of each pattern).
KNEE = [(y, z) for z in (158, 194.5) for y in (-3.25, 3.25)]
RIDGE = [(y, z) for z in (212.5, 227) for y in (-3.0, 3.0)]
KNEE_ALL = [(y, z) for z in (158, 165, 172, 182, 188, 194.5) for y in (-3.25, 3.25)]
RIDGE_ALL = [(y, z) for z in (212.5, 219.5, 223, 227) for y in (-3.0, 3.0)]
FEET = [(x, y) for x in (-12, 4) for y in (-7.5, 7.5)]
CLIPS = (60, 150, 228)

# Diagonal bracing: 3/4 in round steel rods through the column and rafter webs.
ROD_RADIUS = 0.375 * IN
ROD_AREA = math.pi * ROD_RADIUS**2
ROD_STIFFNESS = 200e9 * ROD_AREA  # N per unit strain
ROD_YIELD = 250e6 * 0.334 * IN**2  # N, A36 steel at the threads
ROD_THETA = math.atan2(140, 162)  # slope of the wall rods
LUG_Y, LUG_HALF = 9.0, 0.25  # in; bracket face from the web's centre, clear of the flange tips
ROD_FLAT = 0.0145  # m; half width of the square ends that keep a wall rod from rolling
LUG_GAP = 0.65  # in; from a rod's centreline to each side of its open pocket
LIP = 0.6  # in; straight part of the lip a rod drops behind
LUG_ARM = 1.1  # in; from the centreline back to the arm that holds a pocket
ROD_SLACK = 100.0  # m; a rod this long never pulls, so it stands for one not fitted yet

STEEL = "0.55 0.17 0.12 1"
GALV = "0.72 0.76 0.80 1"
YELLOW = "0.96 0.66 0.07 1"
DARK = "0.13 0.14 0.16 1"


def top(x):
    return 192 + (x - 10) * SLOPE


def canopy(x):
    return 202 + (x - 10) * SLOPE


def _f(values):
    return " ".join(f"{v:.6g}" for v in values)


@dataclass
class Part:
    name: str
    geoms: list[str]
    store: tuple  # position, dyaw, dtilt relative to the installed orientation
    goal: np.ndarray
    grip: np.ndarray  # shoe midpoint in the part frame
    yaw: float
    tilt: float
    spread: float = 0.6
    clamp: float = 15000.0
    width: float = 0.254
    supports: list[str] = field(default_factory=list)


@dataclass(frozen=True)
class Joint:
    """Bolt points shared by two parts; `other` is None for the slab."""

    name: str
    part: str
    other: str | None
    points: tuple  # in the part frame
    other_points: tuple
    normal: tuple
    tolerance: float


@dataclass(frozen=True)
class Rod:
    """A brace that can only pull, between a point on a frame A part and one on a frame B part."""

    name: str
    parts: tuple[str, str]
    points: tuple  # each in its own part's frame

    @property
    def panel(self):
        return self.name[:-1]


class _Steel:
    """Collects box and web geoms for one part; `side` mirrors X for right-hand parts."""

    def __init__(self, name, side, rgba=STEEL):
        self.name, self.side, self.rgba = name, side, rgba
        self.geoms, self.meshes = [], []

    def box(self, x0, x1, y0, y1, z0, z1, extra=""):
        c = np.array([self.side * (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]) * IN
        h = np.array([x1 - x0, y1 - y0, z1 - z0]) * IN / 2
        self.geoms.append(
            f'<geom class="steel" type="box" pos="{_f(c)}" size="{_f(h)}" '
            f'rgba="{self.rgba}" {extra}/>'
        )

    def flange(self, p, q, thickness, width, inward):
        """Plate whose outer face runs p to q; `inward` is +1 if steel lies above the line."""
        p, q = (np.array([self.side * v[0], v[1]]) * IN for v in (p, q))
        d = q - p
        length = np.linalg.norm(d)
        n = np.array([-d[1], d[0]]) / length
        n *= inward * (1 if n[1] > 0 or (n[1] == 0) else -1)
        c = (p + q) / 2 + n * thickness * IN / 2
        angle = -math.atan2(d[1], d[0])
        self._rotated(c, angle, (length / 2, width * IN / 2, thickness * IN / 2))

    def _rotated(self, c, angle, half, y=0.0):
        quat = (math.cos(angle / 2), 0, math.sin(angle / 2), 0)
        self.geoms.append(
            f'<geom class="steel" type="box" pos="{_f((c[0], y, c[1]))}" quat="{_f(quat)}" '
            f'size="{_f(half)}" rgba="{self.rgba}"/>'
        )

    def web(self, polygon, thickness):
        name = f"{self.name}_web{len(self.meshes)}"
        verts = [
            v
            for y in (-thickness / 2, thickness / 2)
            for x, z in polygon
            for v in (self.side * x * IN, y * IN, z * IN)
        ]
        self.meshes.append(f'<mesh name="{name}" vertex="{_f(verts)}"/>')
        self.geoms.append(
            f'<geom type="mesh" mesh="{name}" contype="0" conaffinity="0" '
            f'density="{DENSITY}" rgba="{self.rgba}"/>'
        )

    def bolts(self, joint, points, axis):
        for x, y, z in points:
            c = np.array([self.side * x, y, z]) * IN
            a = np.array(axis, float) * 1.5 * IN
            self.geoms.append(
                f'<geom name="bolt_{joint}_{len(self.geoms)}" type="cylinder" size="0.019" '
                f'fromto="{_f([*(c - a), *(c + a)])}" contype="0" conaffinity="0" mass="0" '
                f'group="4" rgba="0.95 0.78 0.2 1"/>'
            )


def _column_steel(name, side, joints):
    s = _Steel(name, side)
    # Foot plate built around four real 1.25 in holes.
    for x0, x1 in ((-14, -12.625), (-11.375, 3.375), (4.625, 6)):
        s.box(x0, x1, -10, 10, 0, 1)
    for x in (-12, 4):
        for y0, y1 in ((-10, -8.125), (-6.875, 6.875), (8.125, 10)):
            s.box(x - 0.625, x + 0.625, y0, y1, 0, 1)
    s.box(-10, -9.375, -5, 5, 1, canopy(-10))
    # Tapered inner flange: outer face runs from (2, 1) to (10, 150).
    p, q = np.array([2.0, 1.0]), np.array([10.0, 150.0])
    d = q - p
    n = np.array([-d[1], d[0]]) / np.linalg.norm(d)
    c = ((p + q) / 2 + n * 0.375) * IN
    angle = -math.atan2(d[1], side * d[0])
    s._rotated((side * c[0], c[1]), angle, (np.linalg.norm(d) * IN / 2, 6 * IN, 0.375 * IN))
    s.box(9.25, 10, -6, 6, 150, canopy(10))
    s.web(
        [(-9.375, 1), (1.25, 1), (9.25, 150), (9.25, canopy(9.25)), (-9.375, canopy(-9.375))],
        0.375,
    )
    for h in (160.25, 191.75):
        for y in (-5, 0.1875):
            s.box(-9.375, 9.25, y, y + 4.8125, h - 0.25, h + 0.25)
    # Pitched eave seat, then a level bevelled clip for the eave beam.
    s.flange((-12, canopy(-12)), (10, canopy(10)), 0.5, 14, 1)
    s.box(-4, 2, -5, 5, canopy(-4), canopy(-1) + 2)
    for x, z, y in WALL_LUGS[name[-2]]:
        _lug(s, x, z, y)
    s.bolts(f"{joints}_base", [(x, y, 1.6) for x, y in FEET], (0, 0, 0.5))
    s.bolts(f"{joints}_knee", [(10, y, z) for y, z in KNEE_ALL], (1, 0, 0))
    return s


# Wall rods: each column carries a low bracket for one rod of its X and a high one for the other.
WALL_X, WALL_Z = (-6.0, -9.0), (10.0, 150.0)  # in
WALL_LUGS = {
    "a": ((WALL_X[0], WALL_Z[0], 1), (WALL_X[1], WALL_Z[1], 1)),
    "b": ((WALL_X[0], WALL_Z[1], -1), (WALL_X[1], WALL_Z[0], -1)),
}


def _lug(s, x, z, way):
    """Open bracket on the web: a rod goes in from outside the wall and drops in behind a lip."""

    def box(x0, x1, y0, y1, z0, z1):
        s.box(x0, x1, *sorted((way * y0, way * y1)), z0, z1)

    seat = z - (ROD_FLAT / IN / math.cos(ROD_THETA) + LUG_HALF * math.tan(ROD_THETA))
    near, far = LUG_Y - LUG_HALF, LUG_Y + LUG_HALF
    # The arm from the web stands back, so the ball on the rod's end meets only the pocket.
    box(x + LUG_ARM, x + LUG_ARM + 0.375, 0.1875, far, z - 2.0, z + 2.5)
    box(x + LUG_GAP, x + LUG_ARM, near, far, seat - 0.5, z + 2.5)
    box(x - LUG_GAP - 0.5, x + LUG_GAP, near, far, seat - 0.5, seat)
    box(x - LUG_GAP - 0.5, x - LUG_GAP, near, far, seat, seat + LIP)
    # Above the lip the mouth flares, so a rod that arrives up to half an inch short slides in.
    foot, top = np.array([x - LUG_GAP, seat + LIP]), np.array([x - LUG_GAP - 0.5, seat + LIP + 0.6])
    run, thick = top - foot, 0.25
    n = np.array([-run[1], run[0]]) / np.linalg.norm(run)
    c = (foot + top) / 2 + n * thick / 2
    half = np.array([np.linalg.norm(run) / 2, LUG_HALF, thick / 2]) * IN
    angle = -math.atan2(run[1], s.side * run[0])
    s._rotated(np.array([s.side * c[0], c[1]]) * IN, angle, half, way * LUG_Y * IN)


def _rafter_steel(name, side):
    s = _Steel(name, side)
    a, b, c = 10.75, 76.75, 239.25
    low = [(a, 160), (b, top(b) - 18), (c, top(c) - 14)]
    s.flange((a, top(a)), (c, top(c)), 0.625, 10, -1)
    s.flange(low[0], low[1], 0.625, 10, 1)
    s.flange(low[1], low[2], 0.625, 10, 1)
    for (x0, z0), (x1, z1) in zip(low, low[1:]):
        s.web([(x0, z0 + 0.6), (x1, z1 + 0.6), (x1, top(x1) - 0.6), (x0, top(x0) - 0.6)], 0.3125)
    s.box(10, a, -6, 6, 156, 196)
    s.box(c, 240, -6, 6, 209.25, top(c))
    for y in (-4.875, 0.15625):
        s.box(b + 0.4, b + 0.775, y, y + 4.71875, top(b) - 17, top(b) - 0.7)
    for x in CLIPS:
        s.box(x - 3, x + 3, -5, 5, top(x - 3) - 0.3, clip_top(x))
    if side > 0:
        # Drawn once per frame, on the left half.
        return s
    s.bolts(name.replace("rafter", "apex"), [(240, y, z) for y, z in RIDGE_ALL], (1, 0, 0))
    return s


def clip_top(x):
    return canopy(-1) + 2 if x < 0 else top(x) + 1.25


COPE = 88.8  # in; half length of a roof beam's top flange


def _purlin_steel(name):
    """W8x10 roof beam, 190 in long, body origin at its bottom centre.

    The top flange is cut back (coped) at both ends, so a straight driver can reach the bolts.
    """
    s = _Steel(name, 1, GALV)
    d, bf, tw, tf, half = 7.89, 3.94, 0.17, 0.205, 95
    s.box(-bf / 2, bf / 2, -half, half, 0, tf)
    s.box(-bf / 2, bf / 2, -COPE, COPE, d - tf, d)
    s.box(-tw / 2, tw / 2, -half, half, tf, d - tf)
    for end, y in (("a", -90), ("b", 90)):
        s.bolts(f"{name}_{end}", [(x, y, 0) for x in (-1.25, 1.25)], (0, 0, 0.6))
    return s


def _support(centre, angle, along=0.15, across=0.22):
    """Timber pad whose top face passes through `centre` with the given slope."""
    x, y, z = centre
    q = (math.cos(angle / 2), 0, math.sin(angle / 2), 0)
    n = np.array([math.sin(angle), 0, math.cos(angle)])
    c = np.array(centre) - n * 0.05
    out = [
        f'<geom class="timber" type="box" pos="{_f(c)}" quat="{_f(q)}" '
        f'size="{along} {across} 0.05"/>'
    ]
    h = z - 0.10 - along * abs(math.sin(angle))
    if h > 0.02:
        out.append(
            f'<geom class="timber" type="box" pos="{_f((x, y, h / 2))}" '
            f'size="{along * 0.7:.4g} {across * 0.8:.4g} {h / 2:.5g}" rgba="0.30 0.33 0.37 1"/>'
        )
    return out


def _rafter_supports(side, origin):
    out = []
    for x, (p, q) in (
        (38, ((10.75, 160), (76.75, top(76.75) - 18))),
        (196, ((76.75, top(76.75) - 18), (239.25, top(239.25) - 14))),
    ):
        m = (q[1] - p[1]) / (q[0] - p[0])
        z = p[1] + (x - p[0]) * m
        centre = np.array(origin) + np.array([side * x, 0, z]) * IN
        out += _support(centre, -side * math.atan(m))
    return out


def build_parts():
    """All steel in the bay, its delivery racks, grips, and bolted joints."""
    parts, joints, meshes = {}, [], []
    taper = math.atan2(8, 149)
    for f, y in (("a", 0.0), ("b", BAY)):
        row = 0 if f == "a" else 1
        for tag, side in (("l", 1), ("r", -1)):
            name = f"column_{f}{tag}"
            steel = _column_steel(name, side, name)
            meshes += steel.meshes
            # Lying outer flange down, head pointing away from the truck.
            gz = 100.0
            gx = 2 + (gz - 1) * 8 / 149
            store = np.array([-side * 3.7, 10.0 + 1.15 * row, 0.35 + 10 * IN])
            goal = np.array([-side * (HALF_SPAN + KNEE_GAP + APEX_GAP / 2), y, 0.0])
            supports = []
            for z in (40, 165):
                supports += _support((store[0] - side * z * IN, store[1], 0.35), 0)
            parts[name] = Part(
                name,
                steel.geoms,
                (store, 0.0, -side * math.pi / 2),
                goal,
                np.array([side * gx, 0, gz]) * IN,
                0.0,
                side * (math.pi / 2 + taper),
                width=12 * IN,
                supports=supports,
            )
            feet = tuple((side * x * IN, yy * IN, 0.0) for x, yy in FEET)
            world = tuple(tuple(goal + np.array(p)) for p in feet)
            joints.append(Joint(f"{name}_base", name, None, feet, world, (0, 0, 1), 0.0032))

            half = f"rafter_{f}{tag}"
            steel = _rafter_steel(half, side)
            meshes += steel.meshes
            store = np.array([-side * (HALF_SPAN + 3.35), 12.45 + 1.05 * row, -STAND_DROP])
            stand = np.array([-side * (HALF_SPAN + APEX_GAP / 2), STAND_Y, -STAND_DROP])
            supports = _rafter_supports(side, store)
            if row == 0:
                supports += _rafter_supports(side, stand)
            gx = 114.0
            parts[half] = Part(
                half,
                steel.geoms,
                (store, 0.0, 0.0),
                stand,
                np.array([side * gx, 0, top(gx)]) * IN,
                0.0,
                -side * PITCH,
                supports=supports,
            )
            face = tuple((side * 10 * IN, yy * IN, z * IN) for yy, z in KNEE)
            joints.append(Joint(f"{name}_knee", half, name, face, face, (1, 0, 0), 0.0016))
        left = tuple((240 * IN, yy * IN, z * IN) for yy, z in RIDGE)
        right = tuple((-240 * IN, yy * IN, z * IN) for yy, z in RIDGE)
        joints.append(
            Joint(f"apex_{f}l", f"rafter_{f}r", f"rafter_{f}l", right, left, (1, 0, 0), 0.0016)
        )
    for tag, side in (("l", 1), ("r", -1)):
        for i, x in enumerate((-1, *CLIPS)):
            name = f"beam_{tag}{i}"
            steel = _purlin_steel(name)
            z = clip_top(x) * IN
            shift = KNEE_GAP + APEX_GAP / 2 if i == 0 else APEX_GAP / 2
            goal = np.array([-side * (HALF_SPAN + shift - x * IN), BAY / 2, z])
            store = np.array([-side * 6.1, 14.7 + 0.42 * i, 0.35])
            supports = []
            for dx in (-1.6, 1.6):
                supports += _support((store[0] + dx, store[1], 0.35), 0, 0.08, 0.12)
            parts[name] = Part(
                name,
                steel.geoms,
                (store, -math.pi / 2, 0.0),
                goal,
                np.array([0, 0, 7.89 * IN]),
                math.pi / 2,
                0.0,
                clamp=5000.0,
                width=3.94 * IN,
                supports=supports,
            )
            for end, yy, f in (("a", -90, "a"), ("b", 90, "b")):
                mate = f"column_{f}{tag}" if i == 0 else f"rafter_{f}{tag}"
                mine = tuple((dx * IN, yy * IN, 0.0) for dx in (-1.25, 1.25))
                seat = tuple((side * x * IN + dx * IN, 0.0, z) for dx in (-1.25, 1.25))
                joints.append(Joint(f"{name}_{end}", name, mate, mine, seat, (0, 0, 1), 0.0032))
    return parts, joints, meshes


def build_rods():
    """One X of two rods in each side wall and each roof slope.

    The two rods of an X are set 3 in apart in a wall and 1.5 in apart in the roof, so they pass
    without touching. Wall rods sit in brackets that stand out past the column flanges.
    """
    rods = []
    for kind, piece, low, high, off in (
        ("wall", "column", (WALL_X[0], WALL_Z[0]), (WALL_X[0], WALL_Z[1]), LUG_Y),
        ("roof", "rafter", (22.0, top(22) - 8), (222.0, top(222) - 6), 0.0),
    ):
        shift = (WALL_X[1] - WALL_X[0], 0) if kind == "wall" else (0, -1.5)
        for tag, side in (("l", 1), ("r", -1)):
            for k in (0, 1):
                ends = [
                    [side * (x + k * shift[0]) * IN, 0.0, (z + k * shift[1]) * IN]
                    for x, z in (low, high)
                ]
                if k:
                    ends.reverse()
                ends[0][1], ends[1][1] = off * IN, -off * IN
                rods.append(
                    Rod(
                        f"rod_{kind}_{tag}{k}",
                        (f"{piece}_a{tag}", f"{piece}_b{tag}"),
                        tuple(tuple(end) for end in ends),
                    )
                )
    return rods


def _rod_ends(rod, parts):
    """Sites where a rod meets each web, with its hillside washer and nut on the far side."""
    # Frames stand BAY apart, and each rod joins the same kind of part in both.
    span = np.array(rod.points[1]) + [0, BAY, 0] - rod.points[0]
    along = span / np.linalg.norm(span)
    for end, (part, point) in enumerate(zip(rod.parts, rod.points)):
        out = along if end else -along
        geoms = parts[part].geoms
        geoms.append(f'<site name="{rod.name}_{end}" pos="{_f(point)}" size="0.005" group="4"/>')
        for piece, r, a, b, rgba in (
            ("thread", 0.0095, 0.0, 0.055, GALV),
            ("washer", 0.026, 0.004, 0.016, "0.35 0.37 0.40 1"),
            ("nut", 0.016, 0.016, 0.034, "0.95 0.78 0.2 1"),
        ):
            ab = [*(np.array(point) + a * out), *(np.array(point) + b * out)]
            geoms.append(
                f'<geom name="{piece}_{rod.name}_{end}" type="cylinder" size="{r}" '
                f'fromto="{_f(ab)}" contype="0" conaffinity="0" mass="0" group="4" rgba="{rgba}"/>'
            )
    return np.linalg.norm(span)


def _box(pos, half, rgba, cls="crane", extra=""):
    return (
        f'<geom class="{cls}" type="box" pos="{_f(pos)}" size="{_f(half)}" rgba="{rgba}" {extra}/>'
    )


def _head(tag, x):
    jaws = ""
    for s, side in ((1, "p"), (-1, "n")):
        jaws += f"""
        <body name="draw_{tag}{side}">
          <joint name="draw_{tag}{side}" type="slide" axis="0 0 1" range="-0.002 0.075" armature="60"/>
          <inertial pos="0 {s * 0.1} {-HEAD + 0.15}" mass="12" diaginertia="0.2 0.2 0.2"/>
          <geom class="look" type="box" pos="0 {s * 0.10} {-HEAD + 0.17}" size="0.07 0.12 0.035" rgba="{DARK}"/>
          <body name="jaw_{tag}{side}">
            <joint name="jaw_{tag}{side}" type="slide" axis="0 {s} 0" range="0.03 0.26" armature="150"/>
            <inertial pos="0 0 {-HEAD}" mass="14" diaginertia="0.2 0.2 0.2"/>
            <geom name="guide_{tag}{side}" class="crane" priority="2" friction="0.1 0.005 0.0001" solref="0.005 1" type="box" pos="0 {s * 0.022} {-HEAD + 0.03}" size="0.09 0.022 0.13" rgba="{YELLOW}"/>
            <geom name="pad_hook_{tag}{side}" class="pad" type="box" pos="0 {s * 0.0045} {-HEAD - JAW_OPEN_DROP - 0.0175}" size="0.09 0.0395 0.0175"/>
          </body>
        </body>"""
    return f"""
    <body name="carriage_{tag}" pos="0 0 {-BAR_DROP}">
      <joint name="carriage_{tag}" type="slide" axis="{x} 0 0" range="0.4 2.0" armature="100"/>
      <geom class="crane" type="box" size="0.14 0.15 0.12" rgba="{DARK}" density="2000"/>
      <body name="head_{tag}">
        <joint name="head_{tag}" type="hinge" axis="0 1 0" range="-0.4 0.4" armature="20"/>
        <geom class="crane" type="box" pos="0 0 {-0.21}" size="0.08 0.07 0.16" rgba="{YELLOW}" density="2500"/>
        <geom class="crane" type="box" pos="0 0 {-0.40}" size="0.14 0.042 0.06" rgba="{DARK}" density="2500"/>
        <geom name="pad_shoe_{tag}" class="pad" type="box" pos="0 0 {-HEAD + 0.02}" size="0.13 0.044 0.02"/>
        {jaws}
      </body>
    </body>"""


def _truck():
    x, y = PEDESTAL
    g = [
        _box((0, 14.0, 1.0), (0.45, 4.6, 0.16), DARK),
        _box((0, 13.4, 1.24), (1.25, 3.75, 0.08), "0.25 0.27 0.30 1"),
        _box((0, 17.9, 1.75), (1.22, 0.85, 0.95), YELLOW),
        _box((0, 18.2, 2.2), (1.235, 0.45, 0.36), "0.08 0.12 0.16 1", "look"),
        _box((0, 18.77, 0.95), (1.2, 0.06, 0.25), DARK, "look"),
        _box((-0.95, 14.4, 1.55), (0.28, 1.6, 0.22), "0.45 0.48 0.52 1"),
        _box((0.95, 14.4, 1.55), (0.28, 1.6, 0.22), "0.45 0.48 0.52 1"),
        f'<geom class="crane" type="cylinder" pos="{x} {y} 1.6" size="0.62 0.36" rgba="{DARK}"/>',
    ]
    for wy in (11.6, 12.9, 14.2, 17.7):
        for s in (-1, 1):
            g.append(
                f'<geom class="look" type="cylinder" fromto="{s * 0.80} {wy} 0.52 {s * 1.2} {wy} 0.52" '
                'size="0.52" rgba="0.06 0.06 0.07 1"/>'
            )
            g.append(
                f'<geom class="look" type="cylinder" fromto="{s * 1.18} {wy} 0.52 {s * 1.21} {wy} 0.52" '
                'size="0.27" rgba="0.7 0.72 0.75 1"/>'
            )
    for ox, oy in OUTRIGGERS:
        g.append(_box((ox / 2, oy, 0.92), (abs(ox) / 2 + 0.1, 0.13, 0.12), YELLOW))
        g.append(
            f'<geom class="crane" type="cylinder" pos="{ox} {oy} 0.52" size="0.075 0.46" rgba="0.8 0.82 0.85 1"/>'
        )
        g.append(_box((ox, oy, 0.03), (0.4, 0.4, 0.03), "0.42 0.30 0.18 1"))
    return "\n".join(g)


ACTUATORS = {
    # joint: (stiffness, damping, force limit)
    "slew": (3e8, 2.2e7, 6e5),
    "luff": (3e8, 2.2e7, 6e5),
    "extend1": (6e6, 3e5, 1.5e5),
    "extend2": (6e6, 3e5, 1.5e5),
    "tip_level": (1.6e7, 8e5, 1.2e5),
    "yaw": (2e7, 1.2e6, 1.2e5),
    "tilt": (2e7, 1.0e6, 1.2e5),
    "roll": (2e7, 1.0e6, 1.2e5),
    "carriage_i": (3e6, 1.2e5, 6e4),
    "carriage_o": (3e6, 1.2e5, 6e4),
    "head_i": (3e6, 1.5e5, 6e4),
    "head_o": (3e6, 1.5e5, 6e4),
}


def build_erection():
    """Return (xml, parts, joints)."""
    parts, joints, meshes = build_parts()
    bodies, site, equality, tendons = [], [], [], []
    for rod in build_rods():
        length = _rod_ends(rod, parts)
        tendons.append(
            f'<spatial name="{rod.name}" stiffness="{ROD_STIFFNESS / length:.6g}" '
            f'springlength="0 {ROD_SLACK}" group="4" width="{ROD_RADIUS:.5g}">'
            f'<site site="{rod.name}_0"/><site site="{rod.name}_1"/></spatial>'
        )
    for p in parts.values():
        pos, dyaw, dtilt = p.store
        cy, sy, ct, st = (
            math.cos(dyaw / 2),
            math.sin(dyaw / 2),
            math.cos(dtilt / 2),
            math.sin(dtilt / 2),
        )
        quat = (cy * ct, -sy * st, cy * st, sy * ct)
        bodies.append(
            f'<body name="{p.name}" pos="{_f(pos)}" quat="{_f(quat)}">'
            f'<freejoint name="free_{p.name}"/>' + "\n".join(p.geoms) + "</body>"
        )
        site += p.supports
    for name, p in parts.items():
        if name.startswith("column"):
            side = 1 if name.endswith("l") else -1
            for x, y in FEET:
                c = p.goal + np.array([side * x, y, 0]) * IN
                site.append(
                    f'<geom class="site" type="capsule" size="{0.5 * IN}" rgba="0.75 0.78 0.8 1" '
                    f'fromto="{_f([c[0], c[1], -0.05, c[0], c[1], 0.105])}"/>'
                )
            site.append(
                _box(
                    (p.goal[0], p.goal[1], -0.0495), (0.45, 0.45, 0.05), "0.62 0.62 0.60 1", "look"
                )
            )
    for j in joints:
        other = f'body2="{j.other}"' if j.other else ""
        for k in range(len(j.points)):
            equality.append(
                f'<connect name="{j.name}_{k}" body1="{j.part}" {other} '
                f'anchor="{_f(j.points[k])}" active="false" solref="0.008 1" '
                f'solimp="0.98 0.998 0.0005"/>'
            )
    boom = f"""
    <body name="turret" pos="{PEDESTAL[0]} {PEDESTAL[1]} 1.96" euler="0 0 {-math.pi / 2}">
      <joint name="slew" type="hinge" axis="0 0 1" armature="2000"/>
      {_box((-0.25, 0, 0.22), (0.85, 0.62, 0.22), YELLOW)}
      {_box((-1.15, 0, 0.42), (0.38, 0.75, 0.42), DARK)}
      {_box((0, 0.36, 0.72), (0.32, 0.06, 0.34), YELLOW)}
      {_box((0, -0.36, 0.72), (0.32, 0.06, 0.34), YELLOW)}
      <site name="crane_ram_foot" pos="0.62 0 0.30"/>
      <body name="crane_boom" pos="0 0 {PIVOT_Z - 1.96}">
        <joint name="luff" type="hinge" axis="0 -1 0" range="-0.3 1.35" armature="2000"/>
        {_box((2.45, 0, 0), (2.75, 0.21, 0.27), YELLOW, extra='density="420"')}
        {_box((5.12, 0, 0), (0.09, 0.235, 0.295), DARK, "look")}
        <site name="crane_ram_head" pos="2.5 0 -0.28"/>
        <body name="boom2">
          <joint name="extend1" type="slide" axis="1 0 0" range="0 {SECTION_STROKE}" armature="200"/>
          {_box((2.75, 0, 0), (2.52, 0.165, 0.215), "0.90 0.60 0.06 1", extra='density="480"')}
          {_box((5.2, 0, 0), (0.07, 0.185, 0.235), DARK, "look")}
          <body name="boom3">
            <joint name="extend2" type="slide" axis="1 0 0" range="0 {SECTION_STROKE}" armature="200"/>
            {_box((2.85, 0, 0), (2.55, 0.125, 0.165), "0.98 0.72 0.15 1", extra='density="560"')}
            <body name="mast" pos="{BOOM_MIN} 0 0">
              <joint name="tip_level" type="hinge" axis="0 -1 0" armature="200"/>
              <geom class="crane" type="cylinder" fromto="0 -0.2 0 0 0.2 0" size="0.19" rgba="{DARK}" density="1500"/>
              <body name="wrist">
                <joint name="yaw" type="hinge" axis="0 0 1" armature="200"/>
                <geom class="crane" type="cylinder" pos="0 0 -0.26" size="0.20 0.07" rgba="0.7 0.72 0.75 1" density="1500"/>
                {_box((0, 0, -MAST / 2 - 0.12), (0.10, 0.10, MAST / 2 - 0.14), YELLOW, extra='density="1200"')}
                <body name="spreader" pos="0 0 {-MAST}">
                  <joint name="tilt" type="hinge" axis="0 1 0" armature="200"/>
                  <joint name="roll" type="hinge" axis="0 0 1" range="-0.15 0.15" armature="200"/>
                  <geom class="crane" type="cylinder" fromto="0 -0.17 0 0 0.17 0" size="0.15" rgba="{DARK}" density="1500"/>
                  {_box((0, 0, -0.18), (0.13, 0.11, 0.14), YELLOW, extra='density="1500"')}
                  {_box((0, 0, -0.33), (2.1, 0.085, 0.06), YELLOW, extra='density="1000"')}
                  {_head("i", 1)}
                  {_head("o", -1)}
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>"""
    motors = "\n".join(
        f'<position name="{j}" joint="{j}" kp="{kp}" kv="{kv}" forcerange="{-f} {f}"/>'
        for j, (kp, kv, f) in ACTUATORS.items()
    )
    for t in ("ip", "in", "op", "on"):
        motors += f'\n<position name="jaw_{t}" joint="jaw_{t}" kp="1e7" kv="1e5" forcerange="-20000 20000"/>'
        motors += f'\n<position name="draw_{t}" joint="draw_{t}" kp="2e6" kv="3e4" forcerange="-15000 15000"/>'
    xml = f"""
<mujoco model="erection_first_bay">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="100"/>
  <size memory="64M"/>
  <visual>
    <global offwidth="1920" offheight="1080" fovy="45"/>
    <headlight ambient="0.34 0.35 0.38" diffuse="0.25 0.25 0.25" specular="0.1 0.1 0.1"/>
    <quality shadowsize="4096" offsamples="4"/>
    <map znear="0.02" zfar="60" haze="0.6" shadowclip="2.2"/>
    <rgba haze="0.78 0.84 0.90 1"/>
  </visual>
  <statistic center="0 6 2" extent="12"/>
  <asset>
    <texture name="site_sky" type="skybox" builtin="gradient" rgb1="0.80 0.87 0.94" rgb2="0.30 0.48 0.70" width="512" height="512"/>
    <texture name="soil" type="2d" builtin="flat" rgb1="0.47 0.42 0.35" width="512" height="512"/>
    <texture name="slab" type="2d" builtin="checker" rgb1="0.66 0.66 0.64" rgb2="0.63 0.63 0.61" mark="edge" markrgb="0.52 0.52 0.5" width="512" height="512"/>
    <material name="soil" texture="soil" texrepeat="1 1" texuniform="true" specular="0" shininess="0"/>
    <material name="slab" texture="slab" texrepeat="0.33 0.33" texuniform="true" specular="0.1"/>
    {"".join(meshes)}
  </asset>
  <default>
    <default class="steel"><geom contype="1" conaffinity="3" density="{DENSITY}" friction="0.4 0.005 0.0001" solref="0.005 1" solimp="0.95 0.99 0.0005"/></default>
    <default class="site"><geom contype="1" conaffinity="3" friction="0.5 0.005 0.0001" solref="0.005 1" solimp="0.95 0.99 0.0005"/></default>
    <default class="timber"><geom contype="1" conaffinity="3" priority="1" friction="0.7 0.005 0.0001" solref="0.005 1" solimp="0.95 0.99 0.0005" rgba="0.62 0.45 0.26 1"/></default>
    <default class="crane"><geom contype="2" conaffinity="0" density="700"/></default>
    <default class="look"><geom contype="0" conaffinity="0" mass="0"/></default>
    <default class="pad"><geom contype="2" conaffinity="0" priority="2" condim="4" friction="0.6 0.01 0.0001" solref="0.005 1" solimp="0.95 0.99 0.0005" mass="4" rgba="0.75 0.12 0.10 1"/></default>
  </default>
  <worldbody>
    <light directional="true" pos="-9 -8 22" dir="0.45 0.4 -1" diffuse="0.72 0.70 0.64" specular="0.25 0.25 0.25" castshadow="true"/>
    <light directional="true" pos="12 20 15" dir="-0.5 -0.6 -0.7" diffuse="0.16 0.18 0.22" castshadow="false"/>
    <geom name="ground" class="site" type="plane" size="0 0 0.1" pos="0 0 0" material="soil"/>
    <geom class="look" type="box" pos="0 {BAY / 2} -0.048" size="6.9 3.3 0.05" material="slab"/>
    {_truck()}
    {"".join(site)}
    {boom}
    {"".join(bodies)}
  </worldbody>
  <equality>
    {"".join(equality)}
  </equality>
  <tendon>
    {"".join(tendons)}
  </tendon>
  <actuator>
    {motors}
  </actuator>
</mujoco>"""
    for body in ("turret", "crane_boom", "boom2", "boom3", "mast", "wrist", "spreader"):
        xml = xml.replace(f'<body name="{body}"', f'<body name="{body}" gravcomp="1"')
    for t in ("i", "o"):
        for body in (
            f"carriage_{t}",
            f"head_{t}",
            f"draw_{t}p",
            f"draw_{t}n",
            f"jaw_{t}p",
            f"jaw_{t}n",
        ):
            xml = xml.replace(f'<body name="{body}"', f'<body name="{body}" gravcomp="1"')
    return xml, parts, joints
