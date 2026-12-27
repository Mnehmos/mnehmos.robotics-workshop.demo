"""Compose the dual-body robot: two torsos on a reach forklift, each with a tool belt.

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

from .mjcf_parts import _geom, _joint, _plate, _robot_body, _visual
from .panda import load_panda
from .reach_forklift import WAIST_Z, add_reach_forklift
from .scene import _add_arm, _scene_skeleton, _write_scene, values

BODIES = ("a", "b")
SIDES = ("left", "right")
BODY_Y = {"a": 1.0, "b": -1.0}
ACCENT = {"a": (0.98, 0.70, 0.05), "b": (0.88, 0.24, 0.07)}

WAIST_RANGE = 0.8  # rad, each way

BELT_HALF = (0.135, 0.175)
SHOULDER = (0.0, 0.15, 0.44)  # left arm base in the body frame; the right one mirrors y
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


@dataclass(frozen=True)
class Job:
    """A steel beam waiting on two stands, and where each body's hands take it (real metres)."""

    section: str
    depth_m: float
    width_m: float
    flange_m: float
    web_m: float
    length_m: float
    kg_per_m: float
    beam_x_m: float  # beam centreline ahead of the carrier's origin
    stand_y_m: float
    grips_m: tuple[float, float]  # outer and inner hand, from the body's centreline

    @property
    def mass_kg(self) -> float:
        return self.kg_per_m * self.length_m


BENCH = Job("W12x26", 0.310, 0.165, 0.00965, 0.00584, 5.8, 38.7, 1.24, 0.90, (0.54, 0.54))
# The stands sit outside the wheels, so the forklift can drive on between them with the beam up.
ROOF_BEAM = Job("W8x10", 0.200, 0.100, 0.0052, 0.0043, 4.83, 14.9, 1.00, 2.10, (0.25, 0.70))
BAY_PITCH = 5.40
JOBS = {
    "manual": ROOF_BEAM,
    "erect": ROOF_BEAM,
    "bay": ROOF_BEAM,
    "bench": BENCH,
    "roof": ROOF_BEAM,
}

# Half a bay of the metal building, as seats for the roof beams: distance from the building's
# centreline and height of the beam's underside. The steel itself belongs to the building model;
# these frames only stand in for it here.
SEATS_M = ((6.12, 5.14), (4.57, 5.12), (2.29, 5.50), (0.30, 5.83))
FRAME_Y_M = 2.285
CENTRELINE_X_M = 10.56  # ahead of the carrier's origin at its working position

BEAM_TOP = 0.84

# Beam clamp hand: jaws slide in under the top flange, so steel carries the load, not friction.
CLAMP_SEAT = TOOL_MOUNT + 0.045  # pommel top to the face that sits on the flange
JAW_OPEN = 0.064  # leg face to centre
JAW_TRAVEL = 0.0400
JAW_SIDE_GAP = 0.0022  # leg face to flange edge when shut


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


# With the bolting kit, body b wears its driver on the right, so both drivers are on the outer
# hips and reach the two ends of a beam.
_SWAP = {"driver": "hook", "hook": "driver"}
BOLTING_BELTS = {
    "a": HOLSTERS,
    "b": tuple(
        replace(h, name=f"{h.side}_{_SWAP[h.tool]}", tool=_SWAP[h.tool]) if h.tool in _SWAP else h
        for h in HOLSTERS
    ),
}

# Bolting kit: a hex socket on a spring-loaded nose (metres at Panda size, like the rest).
NOSE = 0.110  # driver body to the socket's inner face, nose fully out
SOCKET_DEPTH = 0.005  # a little less than the bolt head, so the socket clears the flange
SOCKET_INNER = 0.0085  # centre to flat; the 3/4 in bolt head is 0.0079
NOSE_TRAVEL = 0.020
NOSE_SPRING_N_PER_M = 3000.0  # real newtons and metres
SOCKET_BITS = {"contype": "9", "conaffinity": "15"}  # bit 8 is for bolt heads only


def arm_prefix(body: str, side: str) -> str:
    return f"{body}_{side}_"


def tool_name(body: str, holster: Holster) -> str:
    """Body name of the free body that lives in this holster."""
    if holster.tool == "clamp":
        return f"{arm_prefix(body, holster.side)}clamp"
    return f"{body}_{holster.tool}"


def _girder(root: ET.Element, world: ET.Element) -> ET.Element:
    """The box girder both torsos stand on, picked up on the forklift's forks."""
    yoke = add_reach_forklift(root, world)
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


def _torso(root: ET.Element, yoke: ET.Element, body: str, belt) -> ET.Element:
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
    for holster in belt:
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


def _socket_nose(root: ET.Element, spindle: ET.Element, name: str) -> None:
    """Extension and hex socket that slide on a spring, so the socket can follow a bolt down."""
    nose = ET.SubElement(spindle, "body", name=f"{name}_nose")
    ET.SubElement(
        nose,
        "joint",
        name=f"{name}_nose",
        type="slide",
        axis="0 0 1",
        range=values((0, NOSE_TRAVEL)),
        stiffness=str(NOSE_SPRING_N_PER_M),
        springref="-0.02",
        damping="15",
        armature="0.01",
    )
    steel = {"material": "chrome", "friction": "0.2 0.005 0.0005", "solref": "0.004 1"}
    shaft = (NOSE - 0.030) / 2
    _geom(nose, "cylinder", (0, 0, -0.030 - shaft), (0.005, shaft), mass="0.05", **steel)
    _geom(
        nose, "cylinder", (0, 0, 0.004 - NOSE), (0.0105, 0.004), mass="0.02", **steel, **SOCKET_BITS
    )
    ET.SubElement(nose, "site", name=f"{name}_tip", pos=values((0, 0, -NOSE)), size="0.001")
    wall = 0.0009  # thin, to pass between the bolt head and the beam's web
    middle = SOCKET_INNER + wall
    for i in range(6):
        angle = i * math.pi / 3
        _geom(
            nose,
            "box",
            (middle * math.cos(angle), middle * math.sin(angle), -NOSE - SOCKET_DEPTH / 2),
            (wall, middle * math.tan(math.pi / 6), SOCKET_DEPTH / 2),
            euler=values((0, 0, angle)),
            mass="0.004",
            **steel,
            **SOCKET_BITS,
        )
    for other in (name, f"{name}_spindle"):
        ET.SubElement(root.find("contact"), "exclude", body1=f"{name}_nose", body2=other)


def _driver(root: ET.Element, tool: ET.Element, name: str, accent: str, bolting: bool) -> None:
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
    collar = 0.008 if bolting else 0.012  # slim enough to pass the web of a beam
    _geom(spindle, "cylinder", (0, 0, -0.012), (collar, 0.012), material="steel", mass="0.05")
    if bolting:
        _socket_nose(root, spindle, name)
    else:
        _geom(spindle, "box", (0, 0, -0.050), (0.005, 0.005, 0.028), material="steel", mass="0.03")
    ET.SubElement(
        root.find("actuator"),
        "velocity",
        name=f"{name}_motor",
        joint=f"{name}_spin",
        kv="0.12" if bolting else "0.02",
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


def _workpiece(
    root: ET.Element, world: ET.Element, job: Job, index_in_bay: int = 0, rack=None
) -> None:
    """A structural I-beam on two stands, for four hands."""
    depth, width = job.depth_m / SCALE, job.width_m / SCALE
    flange, web = job.flange_m / SCALE, job.web_m / SCALE
    half_length, x = job.length_m / SCALE / 2, job.beam_x_m / SCALE
    suffix = f"_{index_in_bay}" if index_in_bay else ""
    lane = index_in_bay * BAY_PITCH / SCALE
    stand_top = BEAM_TOP - depth
    foot = 0.15 if job is BENCH else 0.07  # keep the way clear for the wheels
    for index, s in enumerate((-1, 1)):
        stand = ET.SubElement(
            world if rack is None else rack,
            "body",
            name=f"stand_{index}{suffix}",
            pos=values((x, lane + s * job.stand_y_m / SCALE, 0)),
        )
        _geom(stand, "box", (0, 0, 0.015), (0.17, foot, 0.015), material="rack_mat")
        _geom(
            stand,
            "box",
            (0, 0, stand_top / 2),
            (0.05, 0.05, stand_top / 2 - 0.02),
            material="frame_mat",
        )
        _geom(stand, "box", (0, 0, stand_top - 0.01), (0.09, 0.07, 0.01), material="hazard")
    beam = ET.SubElement(
        world, "body", name="beam" + suffix, pos=values((x, lane, BEAM_TOP - depth / 2))
    )
    ET.SubElement(beam, "freejoint", name="free_beam" + suffix)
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
            mass=str(job.mass_kg / SCALE**3 * area / sum(areas)),
        )


def _roof_frames(world: ET.Element) -> None:
    """Two plain half frames with a flat seat at each roof-beam position."""
    m = 1 / SCALE
    (eave, eave_z), (low, low_z), *_, (ridge, ridge_z) = SEATS_M
    slope = (ridge_z - low_z) / (low - ridge)
    pad = 0.02
    for index, s in enumerate((-1, 1)):
        frame = ET.SubElement(
            world, "body", name=f"frame_{index}", pos=values((0, s * FRAME_Y_M * m, 0))
        )

        def box(x, z, size, material="primer", pitch=0.0, frame=frame):
            _geom(
                frame,
                "box",
                (x * m, 0, z * m),
                [d * m for d in size],
                euler=values((0, pitch, 0)),
                material=material,
                friction="0.6 0.01 0.001",
            )

        box(CENTRELINE_X_M - eave, eave_z / 2 - 0.2, (0.15, 0.10, eave_z / 2 - 0.2))
        # Rafter, its top just under the seats, from the column to the ridge.
        top = ridge_z - 2 * pad - 0.01
        half = eave / 2 / math.cos(math.atan(slope))
        z = top - slope * (eave / 2 - ridge) - 0.15 / math.cos(math.atan(slope))
        box(CENTRELINE_X_M - eave / 2, z, (half, 0.10, 0.15), pitch=-math.atan(slope))
        for distance, height in SEATS_M:
            under = top - slope * (distance - ridge) - 0.03
            box(
                CENTRELINE_X_M - distance,
                (height + under) / 2,
                (0.09, 0.10, (height - under) / 2),
                "hazard",
            )


def _bay_context(world: ET.Element) -> None:
    """Visual continuation of the two portal frames beyond the working half."""
    eave, height = SEATS_M[0]
    low, z0 = SEATS_M[1]
    ridge, z1 = SEATS_M[-1]
    pitch = math.atan((z1 - z0) / (low - ridge))
    half = eave / 2 / math.cos(pitch)
    z = z1 - 0.05 - math.tan(pitch) * (eave / 2 - ridge) - 0.15 / math.cos(pitch)
    for j in range(2):
        parent = world.find(f"body[@name='frame_{j}']")

        def plate(x, h, dx, dy, dz, angle=0.0, material="primer", parent=parent):
            _visual(
                parent,
                "box",
                (x / SCALE, 0, h / SCALE),
                (dx / SCALE, dy / SCALE, dz / SCALE),
                material=material,
                euler=(0, angle, 0),
            )

        for sign in (-1, 1):
            x = CENTRELINE_X_M + sign * eave
            mid = CENTRELINE_X_M + sign * eave / 2
            if sign > 0:
                plate(x, height / 2 - 0.2, 0.15, 0.10, height / 2 - 0.2)
                plate(mid, z, half, 0.1, 0.15, pitch)
            for edge in (-1, 1):
                plate(x + 0.15 * edge, 2.36, 0.015, 0.145, 2.36)
                plate(mid, z + 0.15 * edge / math.cos(pitch), half, 0.14, 0.014, pitch * sign)
            plate(x, 0.035, 0.31, 0.24, 0.035, material="steel")
            plate(x - sign * 0.585, 4.40, 0.56, 0.095, 0.08, sign * 0.54)
            plate(x - sign * 0.18, 4.385, 0.022, 0.16, 0.46, material="frame_mat")
        plate(CENTRELINE_X_M, z1 - 0.15, 0.035, 0.16, 0.235, material="steel")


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
            times(element, "fromto", scale)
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
        if tag == "spatial":
            times(element, "width", scale)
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


def build_dual_body(path: Path | None = None, job: str = "bench", bolting: bool = False) -> str:
    """Return the scene's MJCF, optionally writing it to `path`.

    `job` picks the work: "bench" is the heavy beam on its stands, "roof" is a light roof beam
    and two half frames to set it on. `bolting` swaps in drivers with hex sockets, one on each
    outer hip. "bay" is the roof job with a transverse
    four-place feed rack.
    """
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
        ("primer", "0.45 0.20 0.16 1", "0.3"),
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
    roof = job in ("roof", "bay", "erect", "manual")
    reach = 16 if roof else 4
    ET.SubElement(
        asset, "material", name="floor_mat", texture="floor", texrepeat=values((2 * reach,) * 2)
    )
    size = (reach, reach, 0.1)
    _geom(world, "plane", (0, 0, 0), size, material="floor_mat", name="floor")
    lamp = "4.6 -3.4 8.5" if roof else "1.6 -1.4 3.2"
    ET.SubElement(world, "light", pos=lamp, dir="-0.4 0.4 -1", diffuse="0.8 0.8 0.8")
    ET.SubElement(
        world,
        "light",
        pos="3.0 5.5 7.0" if roof else "1.0 2.2 2.6",
        dir="-0.3 -0.7 -1",
        diffuse="0.35 0.42 0.5",
        castshadow="false",
    )

    yoke = _girder(root, world)
    belts = BOLTING_BELTS if bolting else dict.fromkeys(BODIES, HOLSTERS)
    for body in BODIES:
        torso = _torso(root, yoke, body, belts[body])
        ET.SubElement(contact, "exclude", body1="yoke", body2=f"{body}_torso")
        for side in SIDES:
            _shoulder_arm(root, world, torso, body, side)
        for holster in belts[body]:
            _belt_tool(root, world, body, holster, bolting)
    rack = None
    if job == "bay":
        rack = ET.SubElement(world, "body", name="shuttle")
        # The transfer rail runs below the travel surface. Posts slide in the slots.
        for x in (0.415, 0.585):
            _visual(world, "box", (x, 0, 0.001), (0.018, 10, 0.001), material="black_mat")
        _joint(root, rack, "feed", "slide", "0 -1 0", (-0.1, 8.2), 10000, 2500, 2000, 15)
    for i in range(len(SEATS_M) if job == "bay" else 1):
        _workpiece(root, world, JOBS[job], i, rack)
    if roof:
        _roof_frames(world)
    if job in ("bay", "erect", "manual"):
        _bay_context(world)
    else:
        _person(world)
    _enlarge(root, SCALE)
    if job == "manual":
        from .dexterity import equip

        equip(root, world)
    if job == "erect":
        from .erect import hardware

        hardware(root, world)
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


def _belt_tool(root, world, body: str, holster: Holster, bolting: bool) -> None:
    name = tool_name(body, holster)
    tool = _pommel(world, name, *_holster_pose(body, holster), f"body_{body}")
    if holster.tool == "clamp":
        _clamp(root, tool, name, f"body_{body}")
    elif holster.tool == "driver":
        _driver(root, tool, name, f"body_{body}", bolting)
    else:
        _hook(tool, f"body_{body}")
