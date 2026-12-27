"""Compose the dual-body robot: two torsos on a tracked carrier, each with a tool belt.

The arms use the vendored Panda's shape and joint layout without its hand, built at twice the
size with torque limits scaled to match. No such arm is on sale: it stands in for an industrial
arm that can take a quarter of a structural beam. The wrist carries an
*attachment point* instead: a square bore with two sliding locking pawls. Hands and tools
are separate free bodies that hang on the belt and carry a matching pommel. The pawls wedge
under the pommel's cap and pull it against the bore roof, so contact forces alone hold a
hand to the wrist; there is no weld or other constraint between them.

Dimensions in this file are drawn at the Panda's own size and multiplied by `SCALE` in one
pass at the end (`_enlarge`). Names ending in `_M` or `_KG` are already real metres or kilograms.

Frames: a body frame sits at the waist on the belt plane (x forward, y left, z up). An
attachment-point frame is the Panda flange (z out of the wrist). A tool frame has its origin
at the top of the pommel cap (z back toward the wrist).
"""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from pathlib import Path

from workshop.scenes import SCENE_002
from workshop.world.models import ArmSpec

from .panda import load_panda
from .scene import _add_arm, _scene_skeleton, _write_scene, values

BODIES = ("a", "b")
SIDES = ("left", "right")
BODY_Y = {"a": 1.0, "b": -1.0}
ACCENT = {"a": (0.98, 0.70, 0.05), "b": (0.88, 0.24, 0.07)}

WAIST_Z = 0.98  # belt plane above the floor with the lift at its lowest
LIFT_TRAVEL = 0.35
WAIST_RANGE = 0.8  # rad, each way

BELT_HALF = (0.135, 0.175)
SHOULDER = (0.0, 0.15, 0.44)  # left arm base in the body frame; the right one mirrors y
SOLID = "7"  # collides with bare arm links (bit 1) and both sides' armor (bits 2 and 4)
SHOULDER_TILT = 0.0  # arm base axis above horizontal; tilting it up loses the belt and beam

# Wrist attachment point (metres along the flange axis).
ROOF = 0.012
BORE_HALF = 0.0158
BORE_DEPTH = 0.012
PAWL_TRAVEL = 0.017
PAWL_FORCE = 120.0

# Pommel shared by everything that hangs on a belt (metres below the cap top).
CAP = (0.015, 0.010)  # half width, thickness
NECK = (0.006, 0.018)
COLLAR = (0.025, 0.006)
SHANK = (0.011, 0.024)  # leaves room under the fork for the lift-off
COLLAR_TOP = CAP[1] + NECK[1]
FORK_TOP = COLLAR_TOP + COLLAR[1]
TOOL_MOUNT = FORK_TOP + SHANK[1]

SCALE = 2.0

# AISC W12x26 wide-flange beam, 5.8 m (19 ft) long.
BEAM_DEPTH_M, BEAM_WIDTH_M, BEAM_FLANGE_M, BEAM_WEB_M = 0.310, 0.165, 0.00965, 0.00584
BEAM_LENGTH_M = 5.8
BEAM_KG = 38.7 * BEAM_LENGTH_M
BEAM_X = 0.62

# Tracked carrier. Tracks run from TRACK_X[0] (rear) to TRACK_X[1] (front, short of the stands).
TRACK_X = (-1.55, 0.20)
TRACK_Y, TRACK_HALF_WIDTH, TRACK_RADIUS = 0.62, 0.11, 0.15
TREADS = 34  # tread pads per side; cosmetic, rolled by the controller
DRIVE_RANGE = (-2.5, 0.0)
OUTRIGGER_X = (0.10, -1.38)
OUTRIGGER_REACH, JACK_TRAVEL = 0.34, 0.16
BEAM_TOP = 0.84

# Beam clamp hand: jaws slide in under the top flange, so steel carries the load, not friction.
CLAMP_SEAT = TOOL_MOUNT + 0.045  # pommel top to the face that sits on the flange
JAW_OPEN = 0.064  # leg face to centre
JAW_TRAVEL = 0.0205


@dataclass(frozen=True)
class Holster:
    """One belt position: a slotted fork whose lip a tool must be lifted over."""

    name: str
    side: str
    tool: str  # "clamp" | "driver" | "hook"
    position: tuple[float, float]  # shank centre in the body frame
    outward: float  # heading of the open end of the fork, rad


HOLSTERS = tuple(
    Holster(f"{side}_{tool}", side, tool, (x, sign * y), sign * heading)
    for side, sign in (("left", 1), ("right", -1))
    for tool, x, y, heading in (
        ("clamp", 0.235, 0.125, 0.0),
        ("driver" if side == "left" else "hook", 0.0, 0.275, math.pi / 2),
    )
)


def arm_prefix(body: str, side: str) -> str:
    return f"{body}_{side}_"


def tool_name(body: str, holster: Holster) -> str:
    """Body name of the free body that lives in this holster."""
    if holster.tool == "clamp":
        return f"{arm_prefix(body, holster.side)}clamp"
    return f"{body}_{holster.tool}"


def _geom(parent, kind, pos, size, **attrs):
    attrs = {
        key: value if isinstance(value, str) else values(value) for key, value in attrs.items()
    }
    attrs = {"conaffinity": SOLID, **attrs}
    return ET.SubElement(parent, "geom", type=kind, pos=values(pos), size=values(size), **attrs)


def _plate(asset, parent, name, sections, **attrs):
    """A convex armor block through (z, half depth, half width, x centre, chamfer) sections."""
    if asset.find(f"mesh[@name='{name}']") is None:
        points = []
        for z, dx, dy, cx, cut in sections:
            for sx in (-1, 1):
                for sy in (-1, 1):
                    points += [cx + sx * dx, sy * (dy - cut), z, cx + sx * (dx - cut), sy * dy, z]
        ET.SubElement(asset, "mesh", name=name, vertex=values(points))
    attrs = {"conaffinity": SOLID, **attrs}
    return ET.SubElement(parent, "geom", type="mesh", mesh=name, **attrs)


def _visual(parent, kind, pos, size, **attrs):
    return _geom(parent, kind, pos, size, contype="0", conaffinity="0", mass="0", **attrs)


def _robot_body(parent, name, pos, **attrs):
    return ET.SubElement(parent, "body", name=name, pos=values(pos), gravcomp="1", **attrs)


def _joint(root, body, name, kind, axis, limits, kp, kv, force, armature):
    """A position-servoed joint."""
    ET.SubElement(
        body, "joint", name=name, type=kind, axis=axis, range=values(limits), armature=str(armature)
    )
    ET.SubElement(
        root.find("actuator"),
        "position",
        name=f"{name}_servo",
        joint=name,
        kp=str(kp),
        kv=str(kv),
        ctrlrange=values(limits),
        forcerange=values((-force, force)),
    )


def _hazard(parent, start, step, count, size) -> None:
    """A row of alternating safety blocks."""
    for i in range(count):
        pos = [p + i * d for p, d in zip(start, step)]
        _visual(parent, "box", pos, size, material="hazard" if i % 2 == 0 else "black_mat")


def tread_pose(fraction: float) -> tuple[float, float, float]:
    """Point (x, z) and pitch at a fraction of the way round the track loop."""
    straight = TRACK_X[1] - TRACK_X[0] - 2 * TRACK_RADIUS
    r = TRACK_RADIUS
    s = (fraction % 1.0) * (2 * straight + math.tau * r)
    front, rear = TRACK_X[1] - r, TRACK_X[0] + r
    if s < straight:
        return front - s, 0.0, 0.0  # along the ground, front to rear
    s -= straight
    if s < math.pi * r:
        angle = s / r
        return rear - r * math.sin(angle), r - r * math.cos(angle), angle
    s -= math.pi * r
    if s < straight:
        return rear + s, 2 * r, math.pi
    angle = (s - straight) / r
    return front + r * math.sin(angle), r + r * math.cos(angle), math.pi + angle


def track_loop() -> float:
    """Length once round the track, in design units."""
    return 2 * (TRACK_X[1] - TRACK_X[0] - 2 * TRACK_RADIUS) + math.tau * TRACK_RADIUS


def _crawler(root: ET.Element, world: ET.Element) -> ET.Element:
    """Tracks, deck, engine house, counterweight, and four outriggers on one drive joint."""
    carrier = ET.SubElement(world, "body", name="carrier")
    _joint(root, carrier, "drive", "slide", "1 0 0", DRIVE_RANGE, 400000, 60000, 30000, 0)
    middle, half = sum(TRACK_X) / 2, (TRACK_X[1] - TRACK_X[0]) / 2 - TRACK_RADIUS
    r = TRACK_RADIUS
    for s, side in ((1, "left"), (-1, "right")):
        y = s * TRACK_Y
        _geom(
            carrier,
            "box",
            (middle, y, r + 0.002),
            (half, TRACK_HALF_WIDTH * 0.85, r - 0.022),
            material="rack_mat",
            mass="90",
        )
        for x in (middle - half, middle + half):
            _geom(
                carrier,
                "cylinder",
                (x, y, r + 0.002),
                (r - 0.020, TRACK_HALF_WIDTH * 0.80),
                euler=values((math.pi / 2, 0, 0)),
                material="black_mat",
                mass="25",
            )
        for i in range(6):
            x = middle - half + (i + 0.5) * half / 3
            _visual(
                carrier,
                "cylinder",
                (x, y + s * TRACK_HALF_WIDTH * 0.86, 0.085),
                (0.058, 0.012),
                euler=values((math.pi / 2, 0, 0)),
                material="steel",
            )
        for x in (middle - half, middle + half):
            _visual(
                carrier,
                "cylinder",
                (x, y + s * TRACK_HALF_WIDTH * 0.86, r),
                (0.085, 0.014),
                euler=values((math.pi / 2, 0, 0)),
                material="hazard",
            )
        for i in range(TREADS):
            x, z, pitch = tread_pose(i / TREADS)
            _visual(
                carrier,
                "box",
                (x, y, z + 0.004),
                (track_loop() / TREADS * 0.40, TRACK_HALF_WIDTH, 0.012),
                euler=values((0, pitch, 0)),
                material="black_mat",
                name=f"tread_{side}_{i}",
            )
        # Fender over the track.
        _geom(
            carrier,
            "box",
            (middle, y, 0.345),
            (half + 0.13, TRACK_HALF_WIDTH + 0.015, 0.012),
            material="hazard",
            mass="8",
        )
    _geom(
        carrier,
        "box",
        (middle, 0, 0.27),
        (half + 0.10, 0.52, 0.085),
        material="frame_mat",
        mass="160",
    )
    _hazard(carrier, (0.156, -0.45, 0.27), (0, 0.10, 0), 10, (0.004, 0.05, 0.055))
    # Engine house behind the mast, with louvres, stacks, and a beacon.
    _plate(
        root.find("asset"),
        carrier,
        "engine_house",
        (
            (0.355, 0.36, 0.46, -1.06, 0.03),
            (0.70, 0.36, 0.46, -1.06, 0.03),
            (0.80, 0.29, 0.38, -1.06, 0.03),
        ),
        material="hazard",
        mass="150",
    )
    for s in (-1, 1):
        for i in range(6):
            _visual(
                carrier,
                "box",
                (-1.27 + 0.085 * i, s * 0.462, 0.54),
                (0.022, 0.004, 0.11),
                material="black_mat",
            )
        _visual(carrier, "cylinder", (-1.20, s * 0.24, 0.87), (0.030, 0.10), material="chrome")
    _visual(carrier, "cylinder", (-0.90, 0, 0.83), (0.035, 0.035), rgba="1 0.45 0.05 1")
    # Counterweight slabs hung off the tail.
    for i in range(3):
        _geom(
            carrier,
            "box",
            (-1.60, 0, 0.33 + 0.145 * i),
            (0.11, 0.54 - 0.03 * i, 0.069),
            material="rack_mat",
            mass="70",
        )
    _hazard(carrier, (-1.712, -0.45, 0.33), (0, 0.10, 0), 10, (0.003, 0.05, 0.030))

    for x, end in zip(OUTRIGGER_X, ("front", "rear")):
        for s, side in ((1, "left"), (-1, "right")):
            name = f"outrigger_{end}_{side}"
            arm = ET.SubElement(carrier, "body", name=name, pos=values((x, s * 0.50, 0.425)))
            _joint(
                root,
                arm,
                f"{name}_reach",
                "slide",
                f"0 {s} 0",
                (0, OUTRIGGER_REACH),
                40000,
                6000,
                3000,
                1,
            )
            _geom(arm, "box", (0, s * 0.10, 0), (0.045, 0.20, 0.045), material="steel", mass="15")
            _geom(
                arm, "box", (0, s * 0.31, 0.03), (0.060, 0.055, 0.13), material="hazard", mass="10"
            )
            jack = ET.SubElement(arm, "body", name=f"{name}_jack", pos=values((0, s * 0.31, 0)))
            _joint(
                root,
                jack,
                f"{name}_jack",
                "slide",
                "0 0 -1",
                (0, JACK_TRAVEL),
                40000,
                6000,
                3000,
                1,
            )
            _geom(jack, "cylinder", (0, 0, -0.10), (0.030, 0.14), material="chrome", mass="5")
            _geom(jack, "cylinder", (0, 0, -0.250), (0.085, 0.014), material="black_mat", mass="4")
            for other in (f"{name}_jack", name):
                ET.SubElement(root.find("contact"), "exclude", body1="carrier", body2=other)
    return carrier


def _carrier(root: ET.Element, world: ET.Element) -> ET.Element:
    """The crawler, its twin-column mast, and the box girder both torsos stand on."""
    carrier = _crawler(root, world)
    mast = ET.SubElement(carrier, "body", name="mast", pos="-0.42 0 0")
    for s in (-1, 1):
        _geom(
            mast,
            "box",
            (-0.02, s * 0.20, 1.00),
            (0.095, 0.075, 0.66),
            material="frame_mat",
            mass="45",
        )
        _visual(mast, "box", (0.078, s * 0.20, 1.02), (0.008, 0.030, 0.62), material="steel")
        _visual(mast, "box", (-0.02, s * 0.278, 1.00), (0.05, 0.004, 0.62), material="black_mat")
        # Gusset leaning into the column foot.
        _geom(
            mast,
            "box",
            (0.13, s * 0.20, 0.42),
            (0.030, 0.05, 0.11),
            euler="0 -0.55 0",
            material="frame_mat",
            mass="4",
        )
        _visual(mast, "cylinder", (-0.02, s * 0.075, 0.62), (0.032, 0.26), material="black_mat")
        _visual(mast, "cylinder", (-0.02, s * 0.075, 1.05), (0.019, 0.55), material="chrome")
    _geom(mast, "box", (-0.02, 0, 1.69), (0.11, 0.30, 0.045), material="frame_mat", mass="12")
    _hazard(mast, (0.092, -0.25, 1.69), (0, 0.10, 0), 6, (0.003, 0.05, 0.030))

    yoke = _robot_body(carrier, "yoke", (-0.42, 0, WAIST_Z - 0.22))
    _joint(root, yoke, "lift", "slide", "0 0 1", (0, LIFT_TRAVEL), 150000, 20000, 4000, 5)
    _geom(yoke, "box", (0.13, 0, 0), (0.045, 0.32, 0.17), material="rack_mat", mass="25")
    _geom(yoke, "box", (0.15, 0, 0), (0.07, 1.12, 0.075), material="frame_mat", mass="40")
    for z in (-0.082, 0.082):
        _geom(yoke, "box", (0.15, 0, z), (0.09, 1.13, 0.010), material="steel", mass="8")
    for i in range(-5, 6):
        _visual(yoke, "box", (0.223, i * 0.19, 0), (0.004, 0.010, 0.074), material="rack_mat")
    for y in BODY_Y.values():
        _geom(yoke, "box", (0.29, y, 0), (0.13, 0.12, 0.075), material="frame_mat", mass="10")
        _geom(yoke, "cylinder", (0.42, y, 0.0), (0.150, 0.080), material="rack_mat", mass="12")
        _visual(yoke, "cylinder", (0.42, y, 0.055), (0.153, 0.012), material="hazard")
    return yoke


def _torso(root: ET.Element, yoke: ET.Element, body: str) -> ET.Element:
    accent, asset = f"body_{body}", root.find("asset")
    torso = _robot_body(yoke, f"{body}_torso", (0.42, BODY_Y[body], 0.22))
    _joint(
        root,
        torso,
        f"{body}_waist",
        "hinge",
        "0 0 1",
        (-WAIST_RANGE, WAIST_RANGE),
        9000,
        1500,
        400,
        1,
    )

    def plate(name, *sections, material=accent, **attrs):
        _plate(asset, torso, f"torso_{name}", sections, material=material, **attrs)

    show = {"contype": "0", "conaffinity": "0", "mass": "0"}
    _geom(torso, "cylinder", (0, 0, -0.095), (0.125, 0.045), material="chrome", mass="10")
    # A narrow armored core below a chest that flares out to the shoulders.
    plate(
        "core",
        (-0.05, 0.105, 0.150, 0, 0.03),
        (0.24, 0.100, 0.135, 0, 0.03),
        material="black_mat",
        mass="18",
    )
    plate(
        "chest",
        (0.23, 0.105, 0.130, 0, 0.03),
        (0.40, 0.165, 0.200, -0.01, 0.05),
        (0.56, 0.150, 0.215, -0.02, 0.05),
        (0.64, 0.090, 0.120, -0.03, 0.03),
        material="frame_mat",
        mass="35",
    )
    # Two breast plates, a sternum light, and ribbed abdomen plates.
    for s in (-1, 1):
        _plate(
            asset,
            torso,
            f"torso_breast_{'l' if s > 0 else 'r'}",
            (
                (0.375, 0.030, 0.050, 0.130, 0.012),
                (0.44, 0.034, 0.080, 0.142, 0.015),
                (0.545, 0.030, 0.082, 0.118, 0.015),
            ),
            pos=values((0, s * 0.098, 0)),
            material=accent,
            **show,
        )
        # Hydraulic rams from hips to chest.
        _visual(torso, "cylinder", (0.085, s * 0.142, 0.10), (0.017, 0.075), material="rack_mat")
        _visual(torso, "cylinder", (0.085, s * 0.142, 0.22), (0.010, 0.07), material="chrome")
        # Exhaust stacks on the power pack.
        _visual(torso, "cylinder", (-0.235, s * 0.11, 0.66), (0.024, 0.09), material="chrome")
        _visual(torso, "cylinder", (-0.235, s * 0.11, 0.745), (0.019, 0.006), material="black_mat")
    for i in range(4):
        _visual(
            torso, "box", (0.106, 0, 0.075 + 0.045 * i), (0.008, 0.085, 0.016), material="rack_mat"
        )
    _visual(torso, "box", (0.166, 0, 0.455), (0.008, 0.010, 0.055), material="glow")
    _geom(torso, "box", (-0.215, 0, 0.42), (0.065, 0.17, 0.17), material="rack_mat", mass="20")
    for i in range(5):
        _visual(
            torso, "box", (-0.283, 0, 0.30 + 0.06 * i), (0.004, 0.14, 0.014), material="black_mat"
        )
    # A low helmet set down between the shoulders.
    _geom(torso, "cylinder", (0, 0, 0.655), (0.065, 0.035), material="black_mat", mass="2")
    plate(
        "helmet",
        (0.665, 0.080, 0.070, 0.015, 0.02),
        (0.715, 0.105, 0.092, 0.015, 0.03),
        (0.775, 0.095, 0.088, 0.0, 0.03),
        (0.805, 0.060, 0.060, -0.01, 0.02),
        mass="4",
    )
    _visual(torso, "box", (0.112, 0, 0.732), (0.012, 0.066, 0.016), material="black_mat")
    _visual(torso, "box", (0.122, 0, 0.732), (0.004, 0.056, 0.006), material="glow")
    # The belt: a heavy band with a buckle, corner pouches, and one fork per holster.
    bx, by = BELT_HALF
    for pos, size in (
        ((bx - 0.016, 0, 0), (0.016, by, 0.040)),
        ((-bx + 0.016, 0, 0), (0.016, by, 0.040)),
        ((0, by - 0.016, 0), (bx, 0.016, 0.040)),
        ((0, -by + 0.016, 0), (bx, 0.016, 0.040)),
    ):
        _geom(torso, "box", pos, size, material="belt_mat", mass="0.8")
    for z in (-0.034, 0.034):
        _visual(torso, "box", (0, 0, z), (bx + 0.003, by + 0.003, 0.004), material="black_mat")
    _visual(torso, "box", (bx + 0.004, 0, 0), (0.007, 0.042, 0.034), material="chrome")
    _visual(torso, "box", (bx + 0.010, 0, 0), (0.004, 0.026, 0.019), material=accent)
    for s in (-1, 1):
        _geom(
            torso,
            "box",
            (-0.165, s * 0.10, -0.01),
            (0.030, 0.055, 0.055),
            material="belt_mat",
            mass="1",
        )
    for holster in HOLSTERS:
        _fork(torso, body, holster)
    return torso


def _armor(asset, arm: ET.Element, prefix: str, side: str, accent: str) -> None:
    """Bolt rigid shells over the slim Panda links. The links and joints are unchanged.

    Shells collide with the robot's bodies, tools, work, and the opposite side's shells, but
    not with bare arm links, which already sit inside or beside them.
    """
    bits = ("2", "4") if side == "left" else ("4", "2")
    solid = {"contype": bits[0], "conaffinity": bits[1]}
    links = {f"link{i}": arm.find(f".//body[@name='{prefix}link{i}']") for i in range(2, 7)}
    long_way = values((math.pi / 2, 0, 0))

    def shell(link, name, radius, ends, material, mass, **attrs):
        low, high, cut = ends[0], ends[1], radius * 0.42
        taper = attrs.pop("taper", 1.0)
        _plate(
            asset,
            links[link],
            f"armor_{name}",
            (
                (low, radius * 0.86 * taper, radius * 0.86 * taper, 0, cut * 0.86 * taper),
                (low + 0.018, radius * taper, radius * taper, 0, cut * taper),
                (high - 0.018, radius, radius, 0, cut),
                (high, radius * 0.86, radius * 0.86, 0, cut * 0.86),
            ),
            material=material,
            mass=mass,
            **solid,
            **attrs,
        )

    shell("link2", "bicep", 0.092, (0.075, 0.190), accent, "1.2", euler=long_way)
    shell("link3", "upper", 0.086, (-0.122, -0.045), "frame_mat", "0.8")
    shell("link5", "forearm", 0.082, (-0.305, -0.165), accent, "1.2", taper=1.08)


def _fork(torso: ET.Element, body: str, holster: Holster) -> None:
    """Two prongs under the pommel collar, with a lip all round that gravity seats it in."""
    x, y = holster.position
    reach = (x - BELT_HALF[0]) if holster.outward == 0 else (abs(y) - BELT_HALF[1])
    fork = _robot_body(
        torso, f"{body}_{holster.name}_holster", (x, y, 0), euler=values((0, 0, holster.outward))
    )
    inner, outer = SHANK[0] + 0.0015, 0.033
    mid, half = (inner + outer) / 2, (outer - inner) / 2
    tip = COLLAR[0] + 0.0086
    lip = 0.0035
    contact = {"friction": "0.4 0.005 0.0005", "solref": "0.004 1", "material": f"body_{body}"}
    for s in (-1, 1):
        length = (reach + tip) / 2
        _geom(
            fork,
            "box",
            (tip - length, s * mid, -0.005),
            (length, half, 0.005),
            mass="0.1",
            **contact,
        )
        _geom(
            fork,
            "box",
            (tip - 0.0033, s * mid, lip / 2),
            (0.0033, half, lip / 2),
            mass="0.01",
            **contact,
        )
        _geom(
            fork,
            "box",
            (0, s * (COLLAR[0] + 0.005), lip / 2),
            (tip, 0.003, lip / 2),
            mass="0.01",
            **contact,
        )
    back = COLLAR[0] + 0.002
    _geom(
        fork,
        "box",
        (-(back + reach) / 2, 0, 0.001),
        ((reach - back) / 2, outer, 0.006),
        mass="0.05",
        **contact,
    )


def _attachment_point(root: ET.Element, link7: ET.Element, prefix: str, accent: str) -> None:
    """Square bore plus two wedge pawls on the Panda flange."""
    wrist = _robot_body(link7, f"{prefix}wrist", (0, 0, 0.107), euler=values((0, 0, -math.pi / 4)))
    ET.SubElement(wrist, "site", name=f"{prefix}flange", size="0.003", rgba="0 0 0 0", group="4")
    _geom(wrist, "cylinder", (0, 0, ROOF / 2), (0.042, ROOF / 2), material="steel", mass="0.25")
    _visual(wrist, "cylinder", (0, 0, ROOF / 2), (0.0428, 0.003), material=accent)
    wall = 0.004
    for s in (-1, 1):
        for pos, size, depth in (
            ((s * (BORE_HALF + wall), 0), (wall, BORE_HALF + 2 * wall), BORE_DEPTH),
            ((0, s * (BORE_HALF + wall)), (BORE_HALF, wall), 0.004),  # low, above the pawls
        ):
            _geom(
                wrist,
                "box",
                (*pos, ROOF + depth / 2),
                (*size, depth / 2),
                material="rack_mat",
                friction="0.2 0.005 0.0005",
                mass="0.02",
            )
    for s, label in ((1, "p"), (-1, "n")):
        name = f"{prefix}pawl_{label}"
        pawl = _robot_body(wrist, name, (0, 0, 0))
        _joint(
            root, pawl, name, "slide", f"0 {-s} 0", (0, PAWL_TRAVEL), 40000, 250, PAWL_FORCE, 0.05
        )
        # The tilted face climbs toward the wrist going outward, so closing lifts the cap.
        slope = 0.45
        _geom(
            pawl,
            "box",
            (0, s * 0.0345, 0.0191 + 0.0045 / math.cos(slope)),
            (0.013, 0.012, 0.0045),
            euler=values((-s * slope, 0, 0)),
            material="steel",
            friction="0.15 0.005 0.0005",
            solref="0.004 1",
            solimp="0.95 0.99 0.001",
            mass="0.05",
        )
        ET.SubElement(root.find("contact"), "exclude", body1=name, body2=f"{prefix}wrist")
        ET.SubElement(root.find("contact"), "exclude", body1=name, body2=f"{prefix}link7")
    ET.SubElement(root.find("contact"), "exclude", body1=f"{prefix}pawl_p", body2=f"{prefix}pawl_n")


def _pommel(world: ET.Element, name: str, pos, yaw: float, accent: str) -> ET.Element:
    """A free body with the standard pommel; the caller adds the tool below TOOL_MOUNT."""
    tool = ET.SubElement(world, "body", name=name, pos=values(pos), euler=values((0, 0, yaw)))
    ET.SubElement(tool, "freejoint", name=f"free_{name}")
    top = 0.0
    for (half, thick), material in (
        (CAP, "steel"),
        (NECK, "steel"),
        (COLLAR, accent),
        (SHANK, "steel"),
    ):
        _geom(
            tool,
            "box",
            (0, 0, top - thick / 2),
            (half, half, thick / 2),
            material=material,
            friction="0.4 0.005 0.0005",
            solref="0.004 1",
            solimp="0.95 0.99 0.001",
            density="4000",
        )
        top -= thick
    return tool


def _driver(root: ET.Element, tool: ET.Element, name: str, accent: str) -> None:
    z = -TOOL_MOUNT
    _geom(tool, "cylinder", (0, 0, z - 0.045), (0.026, 0.045), material="rack_mat", mass="0.45")
    _visual(tool, "cylinder", (0, 0, z - 0.045), (0.0266, 0.010), material=accent)
    spindle = ET.SubElement(tool, "body", name=f"{name}_spindle", pos=values((0, 0, z - 0.09)))
    ET.SubElement(
        spindle,
        "joint",
        name=f"{name}_spin",
        type="hinge",
        axis="0 0 1",
        damping="0.0005",
        armature="0.0002",
    )
    _geom(spindle, "cylinder", (0, 0, -0.012), (0.012, 0.012), material="steel", mass="0.05")
    _geom(spindle, "box", (0, 0, -0.050), (0.005, 0.005, 0.028), material="steel", mass="0.03")
    ET.SubElement(
        root.find("actuator"),
        "velocity",
        name=f"{name}_motor",
        joint=f"{name}_spin",
        kv="0.02",
        ctrlrange="-40 40",
        forcerange="-2 2",
    )
    ET.SubElement(root.find("contact"), "exclude", body1=name, body2=f"{name}_spindle")


def _hook(tool: ET.Element, accent: str) -> None:
    z = -TOOL_MOUNT
    _geom(tool, "cylinder", (0, 0, z - 0.030), (0.020, 0.030), material=accent, mass="0.20")
    _geom(tool, "box", (0, 0, z - 0.100), (0.008, 0.008, 0.045), material="steel", mass="0.25")
    _geom(tool, "box", (0.018, 0, z - 0.145), (0.026, 0.008, 0.006), material="steel", mass="0.10")
    _geom(tool, "box", (0.040, 0, z - 0.133), (0.005, 0.008, 0.012), material="steel", mass="0.03")


def _clamp(root: ET.Element, tool: ET.Element, name: str, accent: str) -> None:
    """Beam clamp: a seat for the flange and two powered jaws with toes that reach under it."""
    top, seat = -TOOL_MOUNT, -CLAMP_SEAT
    _geom(
        tool,
        "box",
        (0, 0, (top + seat) / 2),
        (0.040, 0.058, (top - seat) / 2),
        material="frame_mat",
        mass="0.55",
    )
    for s in (-1, 1):
        _visual(tool, "box", (s * 0.041, 0, top - 0.018), (0.003, 0.050, 0.012), material=accent)
    for s, label in ((1, "p"), (-1, "n")):
        jaw = ET.SubElement(tool, "body", name=f"{name}_jaw_{label}")
        _joint(
            root,
            jaw,
            f"{name}_jaw_{label}",
            "slide",
            f"0 {-s} 0",
            (0, JAW_TRAVEL),
            40000,
            800,
            150,
            0.1,
        )
        steel = {"solref": "0.004 1", "solimp": "0.95 0.99 0.001", "friction": "0.6 0.01 0.001"}
        leg = JAW_OPEN + 0.007
        _geom(
            jaw,
            "box",
            (0, s * leg, (top - 0.010 + seat - 0.0145) / 2),
            (0.030, 0.007, (top - 0.010 - seat + 0.0145) / 2),
            material=accent,
            mass="0.12",
            **steel,
        )
        _geom(
            jaw,
            "box",
            (0, s * (JAW_OPEN - 0.007), seat - 0.0110),
            (0.030, 0.008, 0.0035),
            material="chrome",
            mass="0.05",
            **steel,
        )
        ET.SubElement(root.find("contact"), "exclude", body1=name, body2=f"{name}_jaw_{label}")
    ET.SubElement(root.find("contact"), "exclude", body1=f"{name}_jaw_p", body2=f"{name}_jaw_n")


def _workpiece(root: ET.Element, world: ET.Element) -> None:
    """A structural I-beam on two stands, for four hands."""
    depth, width = BEAM_DEPTH_M / SCALE, BEAM_WIDTH_M / SCALE
    flange, web = BEAM_FLANGE_M / SCALE, BEAM_WEB_M / SCALE
    half_length = BEAM_LENGTH_M / SCALE / 2
    stand_top = BEAM_TOP - depth
    for index, s in enumerate((-1, 1)):
        stand = ET.SubElement(
            world, "body", name=f"stand_{index}", pos=values((BEAM_X, s * 0.45, 0))
        )
        _geom(stand, "box", (0, 0, 0.015), (0.17, 0.15, 0.015), material="rack_mat")
        _geom(
            stand,
            "box",
            (0, 0, stand_top / 2),
            (0.05, 0.07, stand_top / 2 - 0.02),
            material="frame_mat",
        )
        _geom(stand, "box", (0, 0, stand_top - 0.01), (0.09, 0.08, 0.01), material="hazard")
    beam = ET.SubElement(world, "body", name="beam", pos=values((BEAM_X, 0, BEAM_TOP - depth / 2)))
    ET.SubElement(beam, "freejoint", name="free_beam")
    areas = (width * flange, width * flange, (depth - 2 * flange) * web)
    boxes = (
        ((0, 0, (depth - flange) / 2), (width / 2, half_length, flange / 2)),
        ((0, 0, (flange - depth) / 2), (width / 2, half_length, flange / 2)),
        ((0, 0, 0), (web / 2, half_length, depth / 2 - flange)),
    )
    for area, (pos, size) in zip(areas, boxes):
        _geom(
            beam,
            "box",
            pos,
            size,
            material="beam_mat",
            friction="0.6 0.01 0.001",
            condim="4",
            solref="0.004 1",
            solimp="0.95 0.99 0.001",
            mass=str(BEAM_KG / SCALE**3 * area / sum(areas)),
        )


def _person(world: ET.Element) -> None:
    """A 1.75 m figure standing clear of the work, only to show the size of the machine."""
    figure = ET.SubElement(world, "body", name="scale_figure", pos=values((0.75, 2.0, 0)))
    m = 1 / SCALE
    for kind, pos, size, material in (
        ("capsule", (0, 0.10, 0.45), (0.075, 0.36), "black_mat"),
        ("capsule", (0, -0.10, 0.45), (0.075, 0.36), "black_mat"),
        ("ellipsoid", (0, 0, 1.15), (0.13, 0.21, 0.33), "hazard"),
        ("capsule", (0, 0.27, 1.10), (0.05, 0.27), "hazard"),
        ("capsule", (0, -0.27, 1.10), (0.05, 0.27), "hazard"),
        ("sphere", (0, 0, 1.60), (0.105,), "steel"),
        ("ellipsoid", (0, 0, 1.66), (0.135, 0.125, 0.09), "chrome"),
    ):
        _visual(figure, kind, [p * m for p in pos], [d * m for d in size], material=material)


def _enlarge(root: ET.Element, scale: float) -> None:
    """Scale lengths by s, masses by s^3, and torques and inertias by s^5.

    Those powers keep every motion on the same clock, so gains tuned at one size still fit.
    """

    def times(element, attr, factor):
        if element.get(attr):
            element.set(attr, values(float(v) * factor for v in element.get(attr).split()))

    slides = {j.get("name") for j in root.iter("joint") if j.get("type") == "slide"}
    for element in root.iter():
        tag = element.tag
        if tag in ("body", "geom", "site", "inertial", "light"):
            times(element, "pos", scale)
        if tag in ("geom", "site"):
            times(element, "size", scale)
        if tag in ("geom", "inertial"):
            times(element, "mass", scale**3)
        if tag == "inertial":
            times(element, "diaginertia", scale**5)
            times(element, "fullinertia", scale**5)
        if tag == "mesh":
            if element.get("file"):
                element.set("scale", values((scale,) * 3))
            times(element, "vertex", scale)
        if tag == "statistic":
            times(element, "center", scale)
            times(element, "extent", scale)
        if tag == "joint":
            slide = element.get("type") == "slide"
            times(element, "armature", scale ** (3 if slide else 5))
            times(element, "damping", scale ** (3 if slide else 5))
            if slide:
                times(element, "range", scale)
        if tag in ("general", "position", "velocity"):
            slide = element.get("joint") in slides
            for attr in ("kp", "kv", "gainprm", "biasprm"):
                times(element, attr, scale ** (3 if slide else 5))
            times(element, "forcerange", scale ** (4 if slide else 5))
            if slide:
                times(element, "ctrlrange", scale)


def build_dual_body(path: Path | None = None) -> str:
    """Return the scene's MJCF, optionally writing it to `path`."""
    root = _scene_skeleton(replace(SCENE_002, id="dual-body", title="Dual-body tool-belt robot"))
    root.find("statistic").attrib.update(center="0.2 0 1.0", extent="2.6")
    world, asset, contact = root.find("worldbody"), root.find("asset"), root.find("contact")
    asset.find("texture[@name='sky']").attrib.update(rgb1="0.46 0.51 0.56", rgb2="0.17 0.20 0.23")
    root.find("visual/headlight").attrib.update(ambient="0.42 0.44 0.47")
    for body, color in ACCENT.items():
        ET.SubElement(
            asset, "material", name=f"body_{body}", rgba=values((*color, 1)), specular="0.4"
        )
    for name, rgba, shine in (
        ("belt_mat", "0.30 0.17 0.08 1", "0.2"),
        ("frame_mat", "0.24 0.27 0.31 1", "0.5"),
        ("black_mat", "0.055 0.06 0.07 1", "0.5"),
        ("chrome", "0.82 0.85 0.88 1", "1"),
        ("hazard", "0.98 0.76 0.05 1", "0.3"),
    ):
        ET.SubElement(asset, "material", name=name, rgba=rgba, specular=shine, shininess="0.6")
    ET.SubElement(asset, "material", name="glow", rgba="0.55 0.95 1 1", emission="1")
    ET.SubElement(asset, "material", name="beam_mat", rgba="0.62 0.66 0.70 1", specular="0.8")
    ET.SubElement(
        asset,
        "texture",
        name="floor",
        type="2d",
        builtin="checker",
        width="512",
        height="512",
        rgb1="0.30 0.32 0.34",
        rgb2="0.34 0.36 0.38",
    )
    ET.SubElement(asset, "material", name="floor_mat", texture="floor", texrepeat="8 8")
    _geom(world, "plane", (0, 0, 0), (4, 4, 0.1), material="floor_mat", name="floor")
    ET.SubElement(world, "light", pos="1.6 -1.4 3.2", dir="-0.4 0.4 -1", diffuse="0.8 0.8 0.8")
    ET.SubElement(
        world,
        "light",
        pos="1.0 2.2 2.6",
        dir="-0.3 -0.7 -1",
        diffuse="0.35 0.42 0.5",
        castshadow="false",
    )

    yoke = _carrier(root, world)
    ET.SubElement(contact, "exclude", body1="yoke", body2="mast")
    ET.SubElement(contact, "exclude", body1="yoke", body2="carrier")
    for body in BODIES:
        torso = _torso(root, yoke, body)
        ET.SubElement(contact, "exclude", body1="yoke", body2=f"{body}_torso")
        for side in SIDES:
            _shoulder_arm(root, world, torso, body, side)
        for holster in HOLSTERS:
            _belt_tool(root, world, body, holster)
    _workpiece(root, world)
    _person(world)
    _enlarge(root, SCALE)
    text = ET.tostring(root, encoding="unicode")
    if path is not None:
        _write_scene(root, path)
    return text


def _shoulder_arm(root, world, torso, body: str, side: str) -> None:
    """Mount a Panda on one shoulder and move its hand onto the belt as a free tool."""
    prefix = arm_prefix(body, side)
    sign = 1 if side == "left" else -1
    pieces = load_panda(prefix)
    _add_arm(
        root, ArmSpec(id=prefix, mount="fixed", prefix=prefix, workspace=((0, 0),) * 3), pieces
    )
    arm = pieces.bodies[0]
    world.remove(arm)
    for name, color in (("white", "0.33 0.36 0.40 1"), ("off_white", "0.42 0.45 0.49 1")):
        material = root.find(f"asset/material[@name='{prefix}{name}']")
        material.attrib.update(rgba=color, specular="0.7", shininess="0.5")
    x, y, z = SHOULDER
    # Base axis outward and up, base x forward.
    tilt = math.pi / 2 - SHOULDER_TILT
    mount = _robot_body(
        torso, f"{prefix}shoulder", (x, sign * y, z), euler=values((-sign * tilt, 0, 0))
    )
    # Shoulder armor wraps the arm base and stops short of the first moving elbow.
    _geom(mount, "cylinder", (0, 0, 0.07), (0.118, 0.055), material=f"body_{body}", mass="6")
    _geom(mount, "cylinder", (0, 0, 0.15), (0.108, 0.035), material="frame_mat", mass="4")
    _visual(mount, "cylinder", (0, 0, 0.187), (0.100, 0.004), material="chrome")
    mount.append(arm)
    _armor(root.find("asset"), arm, prefix, side, f"body_{body}")
    for link in ("link0", "link1"):
        for other in (f"{body}_torso", f"{prefix}shoulder"):
            ET.SubElement(root.find("contact"), "exclude", body1=f"{prefix}{link}", body2=other)
    link7 = arm.find(f".//body[@name='{prefix}link7']")
    hand = link7.find(f"body[@name='{prefix}hand']")
    link7.remove(hand)
    _attachment_point(root, link7, prefix, f"body_{body}")

    # Drop what drove the Panda's own fingers.
    for section, items in (
        ("tendon", pieces.tendons),
        ("equality", pieces.equalities),
        ("actuator", [a for a in pieces.actuators if a.get("name") == f"{prefix}actuator8"]),
    ):
        for item in items:
            root.find(section).remove(item)


def _holster_pose(body: str, holster: Holster):
    x, y = holster.position
    return (x, BODY_Y[body] + y, WAIST_Z + FORK_TOP + 0.0002), holster.outward


def _belt_tool(root, world, body: str, holster: Holster) -> None:
    name = tool_name(body, holster)
    tool = _pommel(world, name, *_holster_pose(body, holster), f"body_{body}")
    if holster.tool == "clamp":
        _clamp(root, tool, name, f"body_{body}")
    elif holster.tool == "driver":
        _driver(root, tool, name, f"body_{body}")
    else:
        _hook(tool, f"body_{body}")
