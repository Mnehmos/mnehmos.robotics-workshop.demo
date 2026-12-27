"""Compose the dual-body robot: two torsos on one lift, each with a tool belt.

Every arm is the unmodified vendored Panda with its hand removed. The wrist carries an
*attachment point* instead: a square bore with two sliding locking pawls. Hands and tools
are separate free bodies that hang on the belt and carry a matching pommel. The pawls wedge
under the pommel's cap and pull it against the bore roof, so contact forces alone hold a
hand to the wrist; there is no weld or other constraint between them.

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
ACCENT = {"a": (0.25, 0.78, 0.72), "b": (0.94, 0.55, 0.22)}

WAIST_Z = 0.98  # belt plane above the floor with the lift at its lowest
LIFT_TRAVEL = 0.35
WAIST_RANGE = 0.8  # rad, each way

TORSO_HALF = (0.11, 0.15)  # half depth, half width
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
HAND_BACK = 0.028  # the Panda hand housing reaches this far behind its own origin

BEAM_HALF = (0.020, 1.45, 0.030)
BEAM_MASS = 6.0
BEAM_X = 0.62
STAND_TOP = 0.78


@dataclass(frozen=True)
class Holster:
    """One belt position: a slotted fork whose lip a tool must be lifted over."""

    name: str
    side: str
    tool: str  # "gripper" | "driver" | "hook"
    position: tuple[float, float]  # shank centre in the body frame
    outward: float  # heading of the open end of the fork, rad


HOLSTERS = tuple(
    Holster(f"{side}_{tool}", side, tool, (x, sign * y), sign * heading)
    for side, sign in (("left", 1), ("right", -1))
    for tool, x, y, heading in (
        ("gripper", 0.235, 0.125, 0.0),
        ("driver" if side == "left" else "hook", 0.0, 0.275, math.pi / 2),
    )
)


def arm_prefix(body: str, side: str) -> str:
    return f"{body}_{side}_"


def tool_name(body: str, holster: Holster) -> str:
    """Body name of the free body that lives in this holster."""
    if holster.tool == "gripper":
        return f"{arm_prefix(body, holster.side)}hand_tool"
    return f"{body}_{holster.tool}"


def _geom(parent, kind, pos, size, **attrs):
    attrs = {
        key: value if isinstance(value, str) else values(value) for key, value in attrs.items()
    }
    return ET.SubElement(parent, "geom", type=kind, pos=values(pos), size=values(size), **attrs)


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


def _carrier(root: ET.Element, world: ET.Element) -> ET.Element:
    """Floor plate, mast, and the lifting yoke both torsos stand on."""
    mast = ET.SubElement(world, "body", name="mast", pos="-0.42 0 0")
    _geom(mast, "box", (0.10, 0, 0.02), (0.42, 0.62, 0.02), material="rack_mat")
    _geom(mast, "box", (0, 0, 0.85), (0.075, 0.11, 0.83), material="bench_mat")
    for side in (-1, 1):
        _visual(mast, "box", (0.078, side * 0.075, 0.90), (0.006, 0.012, 0.72), material="steel")
    yoke = _robot_body(world, "yoke", (-0.42, 0, WAIST_Z - 0.22))
    _joint(root, yoke, "lift", "slide", "0 0 1", (0, LIFT_TRAVEL), 150000, 20000, 4000, 5)
    _geom(yoke, "box", (0.12, 0, 0), (0.035, 0.20, 0.13), material="rack_mat", mass="15")
    _geom(yoke, "box", (0.12, 0, 0), (0.05, 1.06, 0.045), material="wall_mat", mass="25")
    for y in BODY_Y.values():
        _geom(yoke, "box", (0.27, y, 0), (0.15, 0.06, 0.045), material="wall_mat", mass="4")
        _geom(yoke, "cylinder", (0.42, y, 0.0), (0.085, 0.05), material="rack_mat", mass="4")
    return yoke


def _torso(root: ET.Element, yoke: ET.Element, body: str) -> ET.Element:
    accent = f"body_{body}"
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
    dx, dy = TORSO_HALF
    _geom(torso, "cylinder", (0, 0, -0.105), (0.075, 0.06), material="steel", mass="4")
    _geom(torso, "box", (0, 0, 0.10), (dx * 0.8, dy * 0.75, 0.15), material="rack_mat", mass="8")
    _geom(torso, "box", (0, 0, 0.40), (dx, dy, 0.17), material="wall_mat", mass="14")
    _visual(torso, "box", (dx, 0, 0.44), (0.006, dy * 0.72, 0.09), material=accent)
    _visual(torso, "box", (dx + 0.004, 0, 0.30), (0.004, dy * 0.5, 0.012), material="steel")
    _geom(torso, "cylinder", (0, 0, 0.60), (0.035, 0.035), material="steel", mass="1")
    _geom(torso, "box", (0.01, 0, 0.71), (0.075, 0.085, 0.075), material="wall_mat", mass="2")
    _visual(torso, "box", (0.087, 0, 0.72), (0.004, 0.070, 0.028), rgba="0.02 0.03 0.04 1")
    for side in (-1, 1):
        _visual(torso, "sphere", (0.090, side * 0.032, 0.72), (0.011,), rgba="0.55 0.95 1 1")
    # The belt: a padded band with a buckle, and one fork per holster.
    bx, by = BELT_HALF
    for pos, size in (
        ((bx - 0.012, 0, 0), (0.012, by, 0.032)),
        ((-bx + 0.012, 0, 0), (0.012, by, 0.032)),
        ((0, by - 0.012, 0), (bx, 0.012, 0.032)),
        ((0, -by + 0.012, 0), (bx, 0.012, 0.032)),
    ):
        _geom(torso, "box", pos, size, material="belt_mat", mass="0.4")
    _visual(torso, "box", (bx + 0.003, 0, 0), (0.004, 0.030, 0.026), material=accent)
    for holster in HOLSTERS:
        _fork(torso, body, holster)
    return torso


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


def _workpiece(root: ET.Element, world: ET.Element) -> None:
    """A 2.9 m beam on two stands: too long for one body, sized for four hands."""
    for index, s in enumerate((-1, 1)):
        stand = ET.SubElement(
            world, "body", name=f"stand_{index}", pos=values((BEAM_X, s * 0.45, 0))
        )
        _geom(stand, "box", (0, 0, 0.015), (0.16, 0.14, 0.015), material="rack_mat")
        _geom(stand, "box", (0, 0, 0.39), (0.025, 0.04, 0.375), material="rack_mat")
        _geom(stand, "box", (0, 0, STAND_TOP - 0.01), (0.07, 0.06, 0.01), material="wall_mat")
    beam = ET.SubElement(
        world, "body", name="beam", pos=values((BEAM_X, 0, STAND_TOP + BEAM_HALF[2]))
    )
    ET.SubElement(beam, "freejoint", name="free_beam")
    _geom(
        beam,
        "box",
        (0, 0, 0),
        BEAM_HALF,
        material="beam_mat",
        friction="1.0 0.02 0.002",
        condim="4",
        solref="0.004 1",
        solimp="0.95 0.99 0.001",
        mass=str(BEAM_MASS),
    )


def build_dual_body(path: Path | None = None) -> str:
    """Return the scene's MJCF, optionally writing it to `path`."""
    root = _scene_skeleton(replace(SCENE_002, id="dual-body", title="Dual-body tool-belt robot"))
    root.find("statistic").attrib.update(center="0.2 0 1.0", extent="2.6")
    world, asset, contact = root.find("worldbody"), root.find("asset"), root.find("contact")
    for body, color in ACCENT.items():
        ET.SubElement(
            asset, "material", name=f"body_{body}", rgba=values((*color, 1)), specular="0.4"
        )
    ET.SubElement(asset, "material", name="belt_mat", rgba="0.36 0.22 0.12 1", specular="0.15")
    ET.SubElement(asset, "material", name="beam_mat", rgba="0.72 0.55 0.33 1", specular="0.1")
    ET.SubElement(
        asset,
        "texture",
        name="floor",
        type="2d",
        builtin="checker",
        width="512",
        height="512",
        rgb1="0.13 0.16 0.19",
        rgb2="0.15 0.185 0.215",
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
    for body in BODIES:
        torso = _torso(root, yoke, body)
        ET.SubElement(contact, "exclude", body1="yoke", body2=f"{body}_torso")
        for side in SIDES:
            _shoulder_arm(root, world, torso, body, side)
        for holster in HOLSTERS:
            _belt_tool(root, world, body, holster)
    _workpiece(root, world)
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
    x, y, z = SHOULDER
    # Base axis outward and up, base x forward.
    tilt = math.pi / 2 - SHOULDER_TILT
    mount = _robot_body(
        torso, f"{prefix}shoulder", (x, sign * y, z), euler=values((-sign * tilt, 0, 0))
    )
    _geom(mount, "cylinder", (0, 0, -0.03), (0.075, 0.03), material=f"body_{body}", mass="1.5")
    mount.append(arm)
    for link in ("link0", "link1"):
        for other in (f"{body}_torso", f"{prefix}shoulder"):
            ET.SubElement(root.find("contact"), "exclude", body1=f"{prefix}{link}", body2=other)
    link7 = arm.find(f".//body[@name='{prefix}link7']")
    hand = link7.find(f"body[@name='{prefix}hand']")
    link7.remove(hand)
    _attachment_point(root, link7, prefix, f"body_{body}")

    # The hand becomes a belt tool: gravity acts on it, and only the pawls can carry it.
    holster = next(h for h in HOLSTERS if h.side == side and h.tool == "gripper")
    tool = _pommel(world, tool_name(body, holster), *_holster_pose(body, holster), f"body_{body}")
    _visual(
        tool,
        "cylinder",
        (0, 0, -TOOL_MOUNT - HAND_BACK / 2),
        (0.020, HAND_BACK / 2),
        material="steel",
    )
    for part in (hand, *hand.iter("body")):
        part.attrib.pop("gravcomp", None)
    hand.attrib.pop("quat", None)
    hand.set("pos", values((0, 0, -TOOL_MOUNT - HAND_BACK)))
    hand.set("euler", values((math.pi, 0, 0)))
    hand.set("childclass", f"{prefix}panda")
    tool.append(hand)


def _holster_pose(body: str, holster: Holster):
    x, y = holster.position
    return (x, BODY_Y[body] + y, WAIST_Z + FORK_TOP + 0.0002), holster.outward


def _belt_tool(root, world, body: str, holster: Holster) -> None:
    if holster.tool == "gripper":
        return  # added with its arm
    name = tool_name(body, holster)
    tool = _pommel(world, name, *_holster_pose(body, holster), f"body_{body}")
    if holster.tool == "driver":
        _driver(root, tool, name, f"body_{body}")
    else:
        _hook(tool, f"body_{body}")
