"""Compose the unmodified vendored Panda (once or twice) with workshop geometry.

Scene composition is manifest-driven: `build_scene(manifest)` renders any registered
scene. The vendor Panda files stay byte-immutable; per-instance adaptation (finger
friction, grasp site, gripper gains, name prefixing) happens here and in panda.py.
"""

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

from workshop.scenes import SCENE_001, SceneManifest
from workshop.world.catalog import (
    LEVEL_HANG_INSET,
    LEVEL_THICK,
    LEVEL_WIDTH,
    PEG_Y,
    PRY_HANG_INSET,
    PRY_THICK,
    PRY_WIDTH,
    RACK_TOP,
    RAIL_METRIC_X0,
    RAIL_METRIC_Y,
    RAIL_SAE_X0,
    RAIL_SAE_Y,
    SAE_RACK_X,
    THICKNESS,
    socket_radius,
)
from workshop.world.models import ArmSpec, StorageKind, ToolKind, ToolSpec

from .panda import PANDA_DIR, PandaPieces, load_panda

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / "sim").is_dir():
    ROOT = Path(__file__).resolve().parents[1] / "_assets"

PALETTE = (
    (0.25, 0.78, 0.72),
    (0.31, 0.65, 0.92),
    (0.69, 0.53, 0.87),
    (0.94, 0.65, 0.32),
    (0.91, 0.43, 0.40),
    (0.75, 0.80, 0.40),
)

# Scene 002 fixed layout (metres; rationale in docs/decisions/002-expanded-workshop.md).
BENCH_X = (0.365, 0.915, 0.66)  # centre-x, half-x, half-y of the main plate
BAY_X = (1.28, 1.60)  # open bay where arm 2's pedestal lives
# Back-wall panel extent along x: just past the peg field (pegs end at x 0.52). Its old end
# at x 0.90 sat inside arm 2's working area and the hand struck it carrying tools.
WALL_X = (-0.12, 0.62)
WALL_FACE = -0.56
PEDESTAL_BASE = (1.44, 0.0, -0.35)
ARM2_OFFSET = 0.35  # hinge-to-link0 distance; deployed base lands on the bay centre
STOWED_ANGLE = math.pi / 2


def values(items) -> str:
    return " ".join(str(float(x)) for x in items)


def _scene_skeleton(manifest: SceneManifest) -> ET.Element:
    expanded = manifest.id != SCENE_001.id
    root = ET.Element("mujoco", model=f"Mnehmos | {manifest.title}")
    ET.SubElement(
        root,
        "compiler",
        angle="radian",
        autolimits="true",
        meshdir=(PANDA_DIR / "assets").as_posix(),
    )
    ET.SubElement(
        root,
        "option",
        timestep="0.002",
        gravity="0 0 -9.81",
        iterations="60",
        cone="elliptic",
        integrator="implicitfast",
    )
    ET.SubElement(
        root, "size", njmax="6000" if expanded else "4000", nconmax="2000" if expanded else "1000"
    )
    visual = ET.SubElement(root, "visual")
    ET.SubElement(
        visual, "global", offwidth="1600", offheight="1000", azimuth="135", elevation="-40"
    )
    ET.SubElement(visual, "quality", shadowsize="4096", offsamples="4")
    ET.SubElement(
        visual,
        "headlight",
        ambient="0.35 0.38 0.42",
        diffuse="0.55 0.55 0.55",
        specular="0.3 0.3 0.3",
    )
    ET.SubElement(visual, "rgba", haze="0.055 0.075 0.095 1")
    center = "0.40 0.02 0.16" if expanded else "0.32 0 0.18"
    ET.SubElement(root, "statistic", center=center, extent="1.9" if expanded else "1.3")
    ET.SubElement(root, "default")
    asset = ET.SubElement(root, "asset")
    ET.SubElement(
        asset,
        "texture",
        name="sky",
        type="skybox",
        builtin="gradient",
        rgb1="0.10 0.14 0.18",
        rgb2="0.025 0.04 0.06",
        width="512",
        height="3072",
    )
    ET.SubElement(
        asset,
        "material",
        name="bench_mat",
        rgba="0.14 0.19 0.23 1",
        specular="0.25",
        shininess="0.25",
    )
    ET.SubElement(
        asset, "material", name="steel", rgba="0.68 0.75 0.80 1", specular="0.9", shininess="0.7"
    )
    ET.SubElement(
        asset,
        "material",
        name="rack_mat",
        rgba="0.07 0.105 0.135 1",
        specular="0.3",
        shininess="0.2",
    )
    ET.SubElement(asset, "material", name="wall_mat", rgba="0.16 0.20 0.24 1", specular="0.2")
    ET.SubElement(root, "worldbody")
    ET.SubElement(root, "contact")
    ET.SubElement(root, "actuator")
    return root


def _add_arm(
    root: ET.Element, arm: ArmSpec, pieces: PandaPieces, grip_friction: str = "1.8 0.025 0.003"
) -> None:
    """Merge one Panda instance and apply the workshop's per-arm tuning."""
    prefix = arm.prefix
    for default in pieces.defaults:
        root.find("default").append(default)
    for asset in pieces.assets:
        root.find("asset").append(asset)
    world = root.find("worldbody")
    if pieces.light is not None:
        pieces.light.attrib.update(pos="0.5 -0.6 1.8", diffuse="0.85 0.88 0.92", castshadow="true")
        world.append(pieces.light)
        ET.SubElement(
            world,
            "light",
            pos="0.8 0.8 1.3",
            dir="-0.4 -0.5 -1",
            diffuse="0.45 0.55 0.7",
            castshadow="false",
        )
    mount = world
    if arm.mount == "pedestal_hinge":
        mount = _add_pedestal(root, world, arm)
    mount.append(pieces.bodies[0])
    if pieces.tendons:
        tendon = root.find("tendon")
        if tendon is None:
            tendon = ET.SubElement(root, "tendon")
        for item in pieces.tendons:
            tendon.append(item)
    if pieces.equalities:
        equality = root.find("equality")
        if equality is None:
            equality = ET.SubElement(root, "equality")
        for item in pieces.equalities:
            equality.append(item)
    actuator = root.find("actuator")
    for item in pieces.actuators:
        actuator.append(item)
    for item in pieces.excludes:
        root.find("contact").append(item)

    # Workshop tuning (v0.1 adaptations, applied per instance).
    for body in (pieces.bodies[0], *pieces.bodies[0].iter("body")):
        body.set("gravcomp", "1")
    for name in ("left_finger", "right_finger"):
        body = world.find(f".//body[@name='{prefix}{name}']")
        for geom in body.findall("geom"):
            if geom.get("class") != "visual":
                geom.attrib.update(
                    friction=grip_friction,
                    condim="6",
                    solref="0.004 1",
                    solimp="0.95 0.99 0.001",
                )
    hand = world.find(f".//body[@name='{prefix}hand']")
    ET.SubElement(
        hand,
        "site",
        name=f"{prefix}grasp",
        pos="0 0 0.1029",
        size="0.003",
        rgba="0.3 1 0.7 0",
        group="4",
    )
    grip = actuator.find(f"general[@name='{prefix}actuator8']")
    grip.set("gainprm", "0.1568627451 0 0")
    grip.set("biasprm", "0 -1000 -20")
    grip.set("forcerange", "-40 40")


def _add_pedestal(root: ET.Element, world: ET.Element, arm: ArmSpec) -> ET.Element:
    """Hinged pedestal under the bench bay; returns the body the Panda mounts on."""
    pedestal = ET.SubElement(world, "body", name="arm2_pedestal", pos=values(PEDESTAL_BASE))
    ET.SubElement(
        pedestal,
        "geom",
        name="pedestal_column",
        type="box",
        pos="0 0 -0.10",
        size="0.07 0.07 0.12",
        material="rack_mat",
    )
    carriage = ET.SubElement(pedestal, "body", name="arm2_carriage", pos="0 0 0")
    ET.SubElement(
        carriage,
        "joint",
        name="deploy_hinge",
        type="hinge",
        axis="0 1 0",
        range=f"0 {STOWED_ANGLE:.6f}",
        damping="2",
        armature="0.5",
    )
    ET.SubElement(
        root.find("actuator"),
        "position",
        name="deploy_servo",
        joint="deploy_hinge",
        kp="900",
        forcerange="-90 90",
        ctrlrange=f"0 {STOWED_ANGLE:.6f}",
    )
    # Visible linkage from the hinge axle to arm 2's base plate. Visual only (no collision,
    # no mass): the operator saw the pivot floating with no attachment to the arm.
    for name, kind, pos, size, euler in (
        ("deploy_axle", "cylinder", (0, 0, 0), "0.045 0.08", "1.5707963 0 0"),
        (
            "deploy_link",
            "box",
            (0, 0, ARM2_OFFSET / 2),
            values((0.05, 0.05, ARM2_OFFSET / 2)),
            "0 0 0",
        ),
        ("deploy_base_plate", "cylinder", (0, 0, ARM2_OFFSET - 0.006), "0.09 0.006", "0 0 0"),
    ):
        ET.SubElement(
            carriage,
            "geom",
            name=name,
            type=kind,
            pos=values(pos),
            size=size,
            euler=euler,
            material="rack_mat",
            contype="0",
            conaffinity="0",
            mass="0",
        )
    contact = root.find("contact")
    ET.SubElement(contact, "exclude", body1="a2_link0", body2="arm2_pedestal")
    ET.SubElement(contact, "exclude", body1="a2_link0", body2="arm2_carriage")
    mount = ET.SubElement(carriage, "body", name="a2_mount", pos=values((0, 0, ARM2_OFFSET)))
    return mount


def _accent(asset: ET.Element, key: str, index: int) -> str:
    name = f"accent_{key}"
    color = values((*PALETTE[index % len(PALETTE)], 1))
    ET.SubElement(asset, "material", name=name, rgba=color, specular="0.45", shininess="0.3")
    return name


def _label_material(asset: ET.Element, key: str, label_file: str) -> str:
    texture = f"label_texture_{key}"
    material = f"label_material_{key}"
    ET.SubElement(asset, "texture", name=texture, type="2d", file=label_file)
    ET.SubElement(
        asset, "material", name=material, texture=texture, texrepeat="1 1", texuniform="false"
    )
    return material


def _wrench_body(
    world: ET.Element,
    tool: ToolSpec,
    spawn: tuple[float, float, float],
    accent_key: str,
    *,
    ring_bits: tuple[int, int] | None = None,
) -> None:
    """Build a wrench; ``ring_bits`` sets (contype, conaffinity) on the ring segments."""
    length = tool.length
    size = tool.size_mm
    body = ET.SubElement(world, "body", name=tool.id, pos=values(spawn), childclass="tool")
    ET.SubElement(body, "freejoint", name=f"free_{tool.id}")
    half = THICKNESS / 2
    handle_half = length / 2 - 0.024
    ET.SubElement(body, "geom", name=f"handle_{tool.id}", size=values((handle_half, 0.007, half)))
    ET.SubElement(
        body,
        "geom",
        name=f"band_{tool.id}",
        size="0.013 0.0072 0.0004",
        pos=values((0, 0, half + 0.0004)),
        material=f"accent_{accent_key}",
        contype="0",
        conaffinity="0",
        mass="0",
    )
    jaw_x = length / 2 - 0.025
    gap = size / 2000
    ET.SubElement(
        body,
        "geom",
        name=f"jaw_{tool.id}",
        size=values((0.010, gap + 0.006, half)),
        pos=values((jaw_x - 0.008, 0, 0)),
    )
    for side in (-1, 1):
        ET.SubElement(
            body,
            "geom",
            size=values((0.013, 0.004, half)),
            pos=values((jaw_x + 0.009, side * (gap + 0.004), 0)),
        )
    ring_x = -length / 2 + 0.017
    radius = size / 2000 + 0.004
    for segment in range(12):
        angle = segment * math.tau / 12
        segment_geom = ET.SubElement(
            body,
            "geom",
            pos=values((ring_x + radius * math.cos(angle), radius * math.sin(angle), 0)),
            size=values((0.0035, radius * 0.28, half)),
            euler=values((0, 0, angle)),
        )
        if ring_bits is not None:
            segment_geom.set("contype", str(ring_bits[0]))
            segment_geom.set("conaffinity", str(ring_bits[1]))


def _socket_body(world: ET.Element, tool: ToolSpec, spawn: tuple[float, float, float]) -> None:
    """Hollow socket: a polygonal tube that seats over its rail post, with a capped top."""
    r_out = socket_radius(tool.size_mm)
    r_in = tool.size_mm / 2000 + 0.001  # bore; rail posts leave 1.5 mm radial clearance
    half_height = tool.length / 2
    body = ET.SubElement(world, "body", name=tool.id, pos=values(spawn), childclass="tool")
    ET.SubElement(body, "freejoint", name=f"free_{tool.id}")
    segments = 10
    r_c = (r_out + r_in) / 2
    wall = (r_out - r_in) / 2
    seg_half = r_c * math.sin(math.pi / segments) * 1.02
    for index in range(segments):
        angle = index * math.tau / segments
        ET.SubElement(
            body,
            "geom",
            name=f"wall_{tool.id}_{index}",
            type="box",
            pos=values((r_c * math.cos(angle), r_c * math.sin(angle), 0)),
            size=values((wall, seg_half, half_height)),
            euler=values((0, 0, angle)),
        )
    ET.SubElement(
        body,
        "geom",
        name=f"cap_{tool.id}",
        type="cylinder",
        pos=values((0, 0, half_height - 0.002)),
        size=values((r_out, 0.002)),
        material=f"accent_{tool.id}",
    )


def _hang_hole(
    body: ET.Element, key: str, center_x: float, hole_radius: float, half_z: float
) -> None:
    """A ring of small boxes around a through-hole, so the tool can hang on a peg."""
    segments = 8
    ring_radius = hole_radius + 0.0035
    segment_half = ring_radius * math.sin(math.pi / segments) * 1.12
    for index in range(segments):
        angle = index * math.tau / segments
        ET.SubElement(
            body,
            "geom",
            name=f"hole_{key}_{index}",
            pos=values(
                (center_x + ring_radius * math.cos(angle), ring_radius * math.sin(angle), 0)
            ),
            size=values((0.0032, segment_half, half_z)),
            euler=values((0, 0, angle)),
        )


def _level_body(
    world: ET.Element, tool: ToolSpec, spawn: tuple[float, float, float], accent_key: str
) -> None:
    """Torpedo level: extruded beam, contrast end caps, vial windows, hang hole at one end."""
    length = tool.length
    half_len = length / 2
    body = ET.SubElement(world, "body", name=tool.id, pos=values(spawn), childclass="tool")
    ET.SubElement(body, "freejoint", name=f"free_{tool.id}")
    ET.SubElement(
        body,
        "geom",
        name=f"beam_{tool.id}",
        size=values((half_len - 0.011, LEVEL_WIDTH / 2, LEVEL_THICK / 2)),
    )
    for side in (-1, 1):
        ET.SubElement(
            body,
            "geom",
            name=f"cap_{tool.id}_{side}",
            pos=values((side * (half_len - 0.0055), 0, 0)),
            size=values((0.0055, LEVEL_WIDTH / 2 + 0.0006, LEVEL_THICK / 2 + 0.0008)),
            material=f"accent_{accent_key}",
        )
    for index, offset in enumerate((-0.035, 0.0, 0.035)):
        ET.SubElement(
            body,
            "geom",
            name=f"vial_{tool.id}_{index}",
            pos=values((offset, 0, LEVEL_THICK / 2 + 0.0008)),
            size=values((0.014, 0.0045, 0.0008)),
            material=f"accent_{accent_key}",
            contype="0",
            conaffinity="0",
            mass="0",
        )
    _hang_hole(body, tool.id, -half_len + LEVEL_HANG_INSET, 0.0045, LEVEL_THICK / 2)


def _pry_body(
    world: ET.Element, tool: ToolSpec, spawn: tuple[float, float, float], accent_key: str
) -> None:
    """Pry bar: flat stock with a bent claw tip and a hang hole at the flat end."""
    length = tool.length
    half_len = length / 2
    body = ET.SubElement(world, "body", name=tool.id, pos=values(spawn), childclass="tool")
    ET.SubElement(body, "freejoint", name=f"free_{tool.id}")
    ET.SubElement(
        body,
        "geom",
        name=f"stock_{tool.id}",
        size=values((half_len - 0.020, PRY_WIDTH / 2, PRY_THICK / 2)),
    )
    ET.SubElement(
        body,
        "geom",
        name=f"claw_{tool.id}",
        pos=values((half_len - 0.012, 0, 0)),
        size=values((0.014, PRY_WIDTH / 2, 0.0025)),
        euler=values((0, -0.5, 0)),
        material=f"accent_{accent_key}",
    )
    ET.SubElement(
        body,
        "geom",
        name=f"heel_{tool.id}",
        pos=values((-half_len + 0.003, 0, 0)),
        size=values((0.003, PRY_WIDTH / 2 + 0.002, PRY_THICK / 2)),
    )
    _hang_hole(body, tool.id, -half_len + PRY_HANG_INSET, 0.004, PRY_THICK / 2)


def _bench_001(world: ET.Element) -> None:
    bench = ET.SubElement(world, "body", name="workbench")
    ET.SubElement(
        bench,
        "geom",
        name="bench_top",
        type="box",
        pos="0.34 0 -0.035",
        size="0.52 0.47 0.035",
        material="bench_mat",
        friction="1.0 0.01 0.001",
    )
    ET.SubElement(
        bench,
        "geom",
        name="bench_edge",
        type="box",
        pos="0.34 0 -0.08",
        size="0.51 0.46 0.012",
        rgba="0.05 0.075 0.10 1",
    )
    ET.SubElement(
        bench,
        "geom",
        name="hardmount",
        type="cylinder",
        pos="0 0 0.005",
        size="0.095 0.005",
        rgba="0.06 0.085 0.11 1",
    )


def _rack_001(world: ET.Element, manifest: SceneManifest) -> None:
    rack = ET.SubElement(world, "body", name="wrench_rack")
    ET.SubElement(
        rack,
        "geom",
        name="rack_base",
        type="box",
        pos="0.65 0 0.006",
        size="0.118 0.31 0.006",
        material="rack_mat",
    )
    for index, (tool, holder) in enumerate(zip(manifest.tools, manifest.holders)):
        size = tool.size_mm
        x, y, z = holder.position
        ET.SubElement(
            rack,
            "geom",
            name=f"label_{size}",
            type="plane",
            pos=values((0.786, y, RACK_TOP + 0.0005)),
            size="0.027 0.014 0.001",
            euler="0 0 1.570796327",
            material=f"label_material_{size}",
            contype="0",
            conaffinity="0",
        )
        ET.SubElement(
            rack,
            "site",
            name=holder.id,
            pos=values(holder.position),
            type="box",
            size=values((tool.length / 2, 0.029, 0.001)),
            rgba="0 0 0 0",
            group="4",
        )
        for end in (-1, 1):
            end_x = x + end * (tool.length / 2 + 0.007)
            ET.SubElement(
                rack,
                "geom",
                name=f"stop_{size}_{end}",
                type="box",
                pos=values((end_x, y, RACK_TOP + 0.004)),
                size="0.004 0.032 0.004",
                material=f"accent_{size}",
            )
            for side in (-1, 1):
                ET.SubElement(
                    rack,
                    "geom",
                    type="box",
                    pos=values(
                        (x + end * (tool.length / 2 - 0.017), y + side * 0.030, RACK_TOP + 0.004)
                    ),
                    size="0.017 0.003 0.004",
                    material="rack_mat",
                )
        ET.SubElement(
            rack,
            "geom",
            name=f"slot_indicator_{size}",
            type="box",
            pos=values((0.767, y, RACK_TOP + 0.0005)),
            size="0.0015 0.019 0.0005",
            material=f"accent_{size}",
            contype="0",
            conaffinity="0",
        )
        _wrench_body(world, tool, (0.30, y, THICKNESS / 2 + 0.002), str(tool.size_mm))


def _workshop_001(root: ET.Element, manifest: SceneManifest) -> None:
    asset = root.find("asset")
    world = root.find("worldbody")
    for index, (tool, holder) in enumerate(zip(manifest.tools, manifest.holders)):
        _accent(asset, str(tool.size_mm), index)
        _label_material(
            asset,
            str(tool.size_mm),
            (ROOT / "sim" / "assets" / f"label_{tool.size_label}.png").as_posix(),
        )
    tool_default = ET.SubElement(root.find("default"), "default", {"class": "tool"})
    ET.SubElement(
        tool_default,
        "geom",
        type="box",
        material="steel",
        friction="1.3 0.02 0.002",
        condim="4",
        solref="0.004 1",
        solimp="0.95 0.99 0.001",
        density="2200",
    )
    _bench_001(world)
    ET.SubElement(root.find("contact"), "exclude", body1="link0", body2="workbench")
    _rack_001(world, manifest)


def _workshop_002(root: ET.Element, manifest: SceneManifest) -> None:
    asset = root.find("asset")
    world = root.find("worldbody")
    for index, tool in enumerate(manifest.tools):
        _accent(asset, tool.id, index)
        _label_material(
            asset, tool.id, (ROOT / "sim" / "assets" / f"label_{tool.id}.png").as_posix()
        )
    tool_default = ET.SubElement(root.find("default"), "default", {"class": "tool"})
    ET.SubElement(
        tool_default,
        "geom",
        type="box",
        material="steel",
        friction="1.3 0.02 0.002",
        condim="4",
        solref="0.004 1",
        solimp="0.95 0.99 0.001",
        density="2200",
    )
    # Collision bits (scene 002 only; scene 001 keeps the v0.1 model byte for byte).
    # Everything accepts bits 1|2, the workbench accepts only bit 1, and wrench ring
    # segments collide on bit 2. Rings still meet pegs, racks, rails, other tools and
    # the robot (the contact guard sees them), but a wrench lying on the bench rests on
    # its handle and jaws instead of 12 extra ring boxes: resting contacts 1848 -> 840,
    # physics step 1.70 -> 0.86 ms (measured, seed 7).
    ET.SubElement(root.find("default"), "geom", conaffinity="3")

    bench = ET.SubElement(world, "body", name="workbench")
    ET.SubElement(
        bench,
        "geom",
        name="bench_top",
        type="box",
        pos=values((BENCH_X[0], 0, -0.035)),
        size=values((BENCH_X[1], BENCH_X[2], 0.035)),
        material="bench_mat",
        friction="1.0 0.01 0.001",
    )
    ET.SubElement(
        bench,
        "geom",
        name="bench_edge",
        type="box",
        pos=values((BENCH_X[0], 0, -0.08)),
        size=values((BENCH_X[1] - 0.01, BENCH_X[2] - 0.01, 0.012)),
        rgba="0.05 0.075 0.10 1",
    )
    ET.SubElement(
        bench,
        "geom",
        name="hardmount",
        type="cylinder",
        pos="0 0 0.005",
        size="0.095 0.005",
        rgba="0.06 0.085 0.11 1",
    )
    # Bay side-shelves: the deploy swing sweeps only the y≈0 corridor (|y| < ~0.10), so
    # shelves at |y| >= 0.16 stay clear while giving arm 2 real surface beside the bay.
    for side in (-1, 1):
        ET.SubElement(
            bench,
            "geom",
            name=f"shelf_{'left' if side < 0 else 'right'}",
            type="box",
            pos=values((1.43, side * 0.34, -0.035)),
            size=values((0.15, 0.18, 0.035)),
            material="bench_mat",
            friction="1.0 0.01 0.001",
        )
        ET.SubElement(
            bench,
            "geom",
            name=f"shelf_{'left' if side < 0 else 'right'}_edge",
            type="box",
            pos=values((1.43, side * 0.34, -0.08)),
            size=values((0.14, 0.17, 0.012)),
            rgba="0.05 0.075 0.10 1",
        )

    for geom in bench.findall("geom"):
        geom.set("conaffinity", "1")  # rings (bit 2) never rest on the bench

    wall = ET.SubElement(world, "body", name="wall")
    ET.SubElement(
        wall,
        "geom",
        name="wall_panel",
        type="box",
        pos=values(((WALL_X[0] + WALL_X[1]) / 2, -0.58, 0.25)),
        size=values(((WALL_X[1] - WALL_X[0]) / 2, 0.02, 0.25)),
        material="wall_mat",
    )
    pegs = [h for h in manifest.holders if h.kind is StorageKind.WALL_PEG]
    for holder in pegs:
        tool = manifest.tool(holder.tool_id)
        peg_x = holder.position[0]
        peg_z = holder.position[2] + tool.hang_offset
        ET.SubElement(
            wall,
            "geom",
            name=f"peg_{holder.id}",
            type="cylinder",
            pos=values((peg_x, PEG_Y, peg_z)),
            size="0.003 0.045",
            euler="1.5707963 0 0",
            material="steel",
        )
        ET.SubElement(
            wall,
            "geom",
            name=f"peglabel_{holder.id}",
            type="plane",
            pos=values((peg_x, WALL_FACE + 0.001, peg_z + 0.05)),
            size="0.027 0.014 0.001",
            euler="-1.5707963 0 3.14159265",
            material=f"label_material_{tool.id}",
            contype="0",
            conaffinity="0",
        )
        ET.SubElement(
            wall,
            "site",
            name=holder.id,
            pos=values(holder.position),
            type="box",
            size=values((0.020, 0.020, tool.length / 2)),
            rgba="0 0 0 0",
            group="4",
        )

    _handoff_pad(world, manifest)
    _sae_rack(world, manifest)
    _long_tool_tray(world, manifest)
    _rails(world, manifest)
    ET.SubElement(root.find("contact"), "exclude", body1="link0", body2="workbench")
    ET.SubElement(root.find("contact"), "exclude", body1="link0", body2="wall")

    for tool in manifest.tools:
        holder = manifest.holder_for(tool.id)
        _tool_body(world, tool, holder.position, tool.id, ring_bits=(2, 2))


def _handoff_pad(world: ET.Element, manifest: SceneManifest) -> None:
    """Shared staging pad where both arms reach, with an outline marking each spot."""
    pad = manifest.pad
    if pad is None:
        return
    body = ET.SubElement(world, "body", name=pad.body)
    xs = [spot.position[0] for spot in pad.spots]
    ys = [spot.position[1] for spot in pad.spots]
    ET.SubElement(
        body,
        "geom",
        name="handoff_pad_top",
        type="box",
        pos=values(((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, RACK_TOP / 2)),
        size=values((0.07, (max(ys) - min(ys)) / 2 + 0.115, RACK_TOP / 2)),
        material="rack_mat",
    )
    for spot in pad.spots:
        x, y, z = spot.position
        for dx, dy, hx, hy in (
            (0.0, 0.11, 0.055, 0.002),
            (0.0, -0.11, 0.055, 0.002),
            (0.055, 0.0, 0.002, 0.11),
            (-0.055, 0.0, 0.002, 0.11),
        ):
            ET.SubElement(
                body,
                "geom",
                type="box",
                pos=values((x + dx, y + dy, z + 0.0004)),
                size=values((hx, hy, 0.0004)),
                rgba="0.39 0.87 0.82 1",
                contype="0",
                conaffinity="0",
                mass="0",
            )


def _slot_rack(
    world: ET.Element,
    manifest: SceneManifest,
    name: str,
    center: tuple[float, float],
    half: tuple[float, float],
    label_x,
    end_gap: float = 0.007,
) -> None:
    """Bench rack of flat slots: end stops and side rails sized to each stored tool."""
    slots = [h for h in manifest.holders if h.support_body == name]
    if not slots:
        return
    rack = ET.SubElement(world, "body", name=name)
    ET.SubElement(
        rack,
        "geom",
        name=f"{name}_base",
        type="box",
        pos=values((center[0], center[1], RACK_TOP / 2)),
        size=values((half[0], half[1], RACK_TOP / 2)),
        material="rack_mat",
    )
    for holder in slots:
        tool = manifest.tool(holder.tool_id)
        x, y, z = holder.position
        ET.SubElement(
            rack,
            "geom",
            name=f"{name.split('_')[0]}_label_{tool.id}",
            type="plane",
            pos=values((label_x(x, tool), y, RACK_TOP + 0.0005)),
            size="0.027 0.014 0.001",
            euler="0 0 4.71238898",
            material=f"label_material_{tool.id}",
            contype="0",
            conaffinity="0",
        )
        ET.SubElement(
            rack,
            "site",
            name=holder.id,
            pos=values(holder.position),
            type="box",
            size=values((tool.length / 2, 0.029, 0.001)),
            rgba="0 0 0 0",
            group="4",
        )
        for end in (-1, 1):
            end_x = x + end * (tool.length / 2 + end_gap)
            ET.SubElement(
                rack,
                "geom",
                type="box",
                pos=values((end_x, y, RACK_TOP + 0.004)),
                size="0.004 0.032 0.004",
                material=f"accent_{tool.id}",
            )
            for side in (-1, 1):
                ET.SubElement(
                    rack,
                    "geom",
                    type="box",
                    pos=values(
                        (x + end * (tool.length / 2 - 0.017), y + side * 0.030, RACK_TOP + 0.004)
                    ),
                    size="0.017 0.003 0.004",
                    material="rack_mat",
                )


def _sae_rack(world: ET.Element, manifest: SceneManifest) -> None:
    _slot_rack(
        world, manifest, "sae_rack", (SAE_RACK_X, 0.0), (0.118, 0.31), lambda x, _: x + 0.136
    )


def _long_tool_tray(world: ET.Element, manifest: SceneManifest) -> None:
    """Flat tray for levels and pry bars, labelled at each slot's -x end."""
    _slot_rack(
        world,
        manifest,
        "long_tool_tray",
        (0.01, 0.502),
        (0.19, 0.13),
        lambda x, tool: x - tool.length / 2 - 0.035,
        end_gap=0.018,  # a 300 mm level landed on a 3 mm-clear end stop
    )


def _rails(world: ET.Element, manifest: SceneManifest) -> None:
    posts = [h for h in manifest.holders if h.kind is StorageKind.RAIL_POST]
    for arm_id, rail_name, x0, y in (
        ("arm1", "rail_metric", RAIL_METRIC_X0, RAIL_METRIC_Y),
        ("arm2", "rail_sae", RAIL_SAE_X0, RAIL_SAE_Y),
    ):
        arm_posts = sorted((h for h in posts if h.arm_id == arm_id), key=lambda h: h.position[0])
        if not arm_posts:
            continue
        rail = ET.SubElement(world, "body", name=rail_name)
        ET.SubElement(
            rail,
            "geom",
            name=f"{rail_name}_bar",
            type="box",
            pos=values(((arm_posts[0].position[0] + arm_posts[-1].position[0]) / 2, y, 0.006)),
            size=values(
                (
                    (arm_posts[-1].position[0] - arm_posts[0].position[0]) / 2 + 0.03,
                    0.028,
                    0.006,
                )
            ),
            material="rack_mat",
        )
        for holder in arm_posts:
            tool = manifest.tool(holder.tool_id)
            post_radius = tool.size_mm / 2000 - 0.0005  # socket bore minus 1.5 mm
            ET.SubElement(
                rail,
                "geom",
                name=f"post_{holder.id}",
                type="cylinder",
                pos=values((holder.position[0], y, RACK_TOP + 0.004)),
                size=values((post_radius, 0.008)),
                material="steel",
            )
            ET.SubElement(
                rail,
                "geom",
                name=f"raillabel_{holder.id}",
                type="plane",
                pos=values((holder.position[0], y + 0.029, RACK_TOP + 0.0005)),
                size="0.020 0.012 0.001",
                euler="-1.5707963 0 3.14159265",
                material=f"label_material_{tool.id}",
                contype="0",
                conaffinity="0",
            )
            ET.SubElement(
                rail,
                "site",
                name=holder.id,
                pos=values(holder.position),
                type="box",
                size="0.018 0.018 0.001",
                rgba="0 0 0 0",
                group="4",
            )


def build_scene(destination: Path | None = None, manifest: SceneManifest | None = None) -> str:
    """Return an MJCF scene for the manifest (default: scene 001, the v0.1 demo)."""
    manifest = manifest or SCENE_001
    root = _scene_skeleton(manifest)
    for arm in manifest.arms:
        # Scene 001 keeps the v0.1 pads. Scene 002 pads resist twist about the contact
        # normal (hung wrenches pivoted in the grip); sliding friction stays 1.8, since
        # 2.0 let a released socket ride away on one finger.
        grip = "1.8 0.025 0.003" if manifest.id == SCENE_001.id else "1.8 0.06 0.003"
        _add_arm(root, arm, load_panda(arm.prefix), grip)
    if manifest.id == SCENE_001.id:
        _workshop_001(root, manifest)
    else:
        _workshop_002(root, manifest)
    if destination:
        _write_scene(root, destination)
    return ET.tostring(root, encoding="unicode")


def _write_scene(root: ET.Element, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    root.find("compiler").set(
        "meshdir", Path(os.path.relpath(PANDA_DIR / "assets", destination.parent)).as_posix()
    )
    for texture in root.find("asset").findall("texture"):
        if texture.get("file"):
            texture.set(
                "file",
                Path(os.path.relpath(texture.get("file"), destination.parent)).as_posix(),
            )
    ET.indent(root)
    destination.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")


def _tool_body(
    world: ET.Element,
    tool: ToolSpec,
    spawn: tuple[float, float, float],
    accent_key: str,
    *,
    ring_bits: tuple[int, int] | None = None,
) -> None:
    if tool.kind.value.startswith("socket"):
        _socket_body(world, tool, spawn)
    elif tool.kind is ToolKind.LEVEL:
        _level_body(world, tool, spawn, accent_key)
    elif tool.kind is ToolKind.PRY_BAR:
        _pry_body(world, tool, spawn, accent_key)
    else:
        _wrench_body(world, tool, spawn, accent_key, ring_bits=ring_bits)


def build_showcase(tool: ToolSpec, manifest: SceneManifest, index: int = 0) -> str:
    """A presentation-only studio scene holding exactly one tool for inspection.

    No robot, no storage, no planner: a turntable disc under a three-point light rig.
    Physics is real (the tool drops and settles); nothing is welded or posed live.
    """
    root = ET.Element("mujoco", model=f"Mnehmos | Inspect {tool.id}")
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(
        root,
        "option",
        timestep="0.002",
        gravity="0 0 -9.81",
        iterations="60",
        cone="elliptic",
        integrator="implicitfast",
    )
    ET.SubElement(root, "size", njmax="2000", nconmax="500")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(
        visual, "global", offwidth="1400", offheight="960", azimuth="135", elevation="-22"
    )
    ET.SubElement(visual, "quality", shadowsize="4096", offsamples="8")
    ET.SubElement(
        visual,
        "headlight",
        ambient="0.30 0.33 0.38",
        diffuse="0.40 0.42 0.46",
        specular="0.25 0.25 0.25",
    )
    ET.SubElement(visual, "rgba", haze="0.06 0.08 0.10 1")
    ET.SubElement(root, "statistic", center="0 0 0.04", extent="0.75")
    default = ET.SubElement(root, "default")
    tool_default = ET.SubElement(default, "default", {"class": "tool"})
    ET.SubElement(
        tool_default,
        "geom",
        type="box",
        material="steel",
        friction="1.3 0.02 0.002",
        condim="4",
        solref="0.004 1",
        solimp="0.95 0.99 0.001",
        density="2200",
    )
    asset = ET.SubElement(root, "asset")
    ET.SubElement(
        asset,
        "texture",
        name="sky",
        type="skybox",
        builtin="gradient",
        rgb1="0.12 0.16 0.20",
        rgb2="0.02 0.03 0.05",
        width="512",
        height="3072",
    )
    ET.SubElement(
        asset, "material", name="steel", rgba="0.68 0.75 0.80 1", specular="0.9", shininess="0.7"
    )
    ET.SubElement(
        asset,
        "material",
        name="turntable",
        rgba="0.11 0.16 0.20 1",
        specular="0.35",
        shininess="0.3",
    )
    _accent(asset, tool.id, index)
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(
        world,
        "light",
        pos="0.55 -0.45 1.05",
        dir="-0.35 0.30 -1",
        diffuse="0.95 0.97 1.0",
        specular="0.5 0.5 0.5",
        castshadow="true",
    )
    ET.SubElement(
        world,
        "light",
        pos="-0.5 0.4 0.7",
        dir="0.4 -0.35 -0.6",
        diffuse="0.38 0.42 0.5",
        castshadow="false",
    )
    ET.SubElement(
        world,
        "light",
        pos="0.1 0.7 0.5",
        dir="-0.05 -0.5 -0.4",
        diffuse="0.30 0.30 0.36",
        castshadow="false",
    )
    studio = ET.SubElement(world, "body", name="studio")
    ET.SubElement(
        studio,
        "geom",
        name="turntable",
        type="cylinder",
        pos="0 0 -0.006",
        size="0.34 0.006",
        material="turntable",
        friction="1.0 0.01 0.001",
    )
    ET.SubElement(
        studio,
        "geom",
        name="floor",
        type="box",
        pos="0 0 -0.03",
        size="1.2 1.2 0.02",
        material="turntable",
        friction="1.0 0.01 0.001",
    )
    _tool_body(world, tool, (0.0, 0.0, 0.12), tool.id)
    return ET.tostring(root, encoding="unicode")
