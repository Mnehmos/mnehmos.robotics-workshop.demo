"""Parameterized machine heads for the fabrication cell. All lengths in metres."""

import math
from xml.etree import ElementTree as ET

import numpy as np

from workshop.robotics.scene import values

STEEL = ".54 .62 .69 1"
BLACK = ".06 .083 .107 1"
BRASS = ".93 .46 .115 1"
COPPER = ".84 .32 .115 1"
PITCH = 0.00175
STROKE = 0.016
TURN = STROKE / PITCH


def cylinder(body, a, b, r, color, **attrs):
    return ET.SubElement(
        body, "geom", type="cylinder", fromto=values([*a, *b]), size=str(r), rgba=color, **attrs
    )


def axial(body, z0, z1, r, c):
    return cylinder(body, [0, 0, z0], [0, 0, z1], r, c)


def box(body, p, s, c, **kw):
    return ET.SubElement(body, "geom", type="box", pos=values(p), size=values(s), rgba=c, **kw)


def flange(hand):
    # Preserve empty finger joint coordinates for compatibility with the Panda actuators.
    for item in hand.iter("body"):
        for g in item.findall("geom"):
            item.remove(g)
    for g in hand.findall("geom"):
        hand.remove(g)
    axial(hand, 0, 0.012, 0.049, STEEL)
    axial(hand, 0.012, 0.022, 0.045, BLACK)
    for a in np.arange(8) * math.pi / 4:
        x, y = 0.039 * math.cos(a), 0.039 * math.sin(a)
        cylinder(hand, [x, y, 0.022], [x, y, 0.026], 0.0036, STEEL)


def plasma(hand):
    axial(hand, 0.022, 0.050, 0.033, BLACK)
    axial(hand, 0.05, 0.141, 0.022, ".035 .50 .52 1")
    for z in (0.059, 0.069, 0.126, 0.137):
        axial(hand, z, z + 0.004, 0.0235, BLACK)
    box(hand, [0.024, 0, 0.086], [0.009, 0.015, 0.025], STEEL)
    axial(hand, 0.141, 0.158, 0.025, STEEL)
    axial(hand, 0.158, 0.187, 0.019, BLACK)
    for z in np.arange(0.160, 0.18, 0.005):
        axial(hand, z, z + 0.002, 0.020, ".18 .215 .23 1")
    axial(hand, 0.187, 0.199, 0.0165, COPPER)
    axial(hand, 0.199, 0.205, 0.013, BRASS)
    axial(hand, 0.205, 0.2089, 0.008, COPPER)
    for a in np.arange(10) * math.pi / 5:
        x, y = 0.0148 * math.cos(a), 0.0148 * math.sin(a)
        cylinder(hand, [x, y, 0.198], [x, y, 0.1993], 0.0012, BLACK)


def mig(hand):
    axial(hand, 0.022, 0.064, 0.033, BLACK)
    axial(hand, 0.025, 0.052, 0.034, ".77 .18 .07 1")
    head = ET.SubElement(hand, "body", name="p3_index", gravcomp="1")
    ET.SubElement(
        head,
        "joint",
        name="index",
        limited="false",
        type="hinge",
        axis="0 0 1",
        damping=".025",
        armature=".002",
    )
    ET.SubElement(head, "inertial", pos="-.02 0 .14", mass=".35", diaginertia=".001 .001 .0006")
    axial(head, 0.064, 0.091, 0.026, STEEL)
    axial(head, 0.091, 0.107, 0.021, BLACK)
    points = [
        [0, 0, 0.107],
        [-0.007, 0, 0.124],
        [-0.043, 0, 0.151],
        [-0.052, 0, 0.17],
        [-0.046, 0, 0.1979],
    ]
    for a, b in zip(points[:-1], points[1:], strict=True):
        cylinder(head, a, b, 0.011, STEEL)
        ET.SubElement(head, "geom", type="sphere", pos=values(b), size=".011", rgba=STEEL)

    def part(a, b, r, c):
        cylinder(head, [-a, 0, 0.2439 - a], [-b, 0, 0.2439 - b], r, c)

    part(0.046, 0.039, 0.013, BLACK)
    part(0.039, 0.033, 0.012, BRASS)
    part(0.033, 0.014, 0.0105, COPPER)
    part(0.014, 0.010, 0.009, COPPER)
    part(0.010, 0.008, 0.0028, BRASS)
    part(0.008, 0, 0.00065, STEEL)
    ET.SubElement(head, "site", name="wire", pos="-.008 0 .2359", size=".001")


def spindle(hand):
    axial(hand, 0.022, 0.043, 0.035, BLACK)
    axial(hand, 0.043, 0.106, 0.029, BRASS)
    for a in np.arange(12) * math.pi / 6:
        box(
            hand,
            [0.029 * math.cos(a), 0.029 * math.sin(a), 0.073],
            [0.0015, 0.002, 0.024],
            BLACK,
            euler=values([0, 0, a]),
        )
    axial(hand, 0.106, 0.131, 0.023, BLACK)
    axial(hand, 0.131, 0.145, 0.020, STEEL)
    rotor = ET.SubElement(hand, "body", name="p0_socket", gravcomp="1")
    ET.SubElement(
        rotor,
        "joint",
        name="spindle",
        limited="false",
        axis="0 0 1",
        damping=".0002",
        armature=".00004",
    )
    ET.SubElement(
        rotor, "inertial", pos="0 0 .174", mass=".134", diaginertia=".00004 .00004 .00002"
    )
    axial(rotor, 0.145, 0.169, 0.009, STEEL)
    axial(rotor, 0.169, 0.183, 0.014, BLACK)
    axial(rotor, 0.171, 0.175, 0.0145, STEEL)
    box(rotor, [0.014, 0, 0.178], [0.0005, 0.002, 0.005], BRASS)
    for k in range(6):
        a = k * math.pi / 3
        box(
            rotor,
            [0.012 * math.cos(a), 0.012 * math.sin(a), 0.18845],
            [0.00185, 0.007, 0.00545],
            BLACK,
            name=f"flat{k}",
            euler=values([0, 0, a]),
            friction=".22 .001 .0001",
            solref=".004 1",
            solimp=".995 .999 .001",
        )


def equip(root):
    world = root.find("worldbody")
    for i, tool in [(0, spindle), (1, plasma), (3, mig)]:
        hand = world.find(f".//body[@name='p{i}_hand']")
        flange(hand)
        tool(hand)
    for j in range(2):
        bolt = world.find(f".//body[@name='bolt{j}']")
        for g in bolt.findall("geom"):
            if g.get("euler"):
                g.set("size", values([0.0095, 0.0095 / math.sqrt(3), 0.00375]))
                g.set("pos", "0 0 .00675")
                g.attrib.update(friction=".22 .001 .0001", solref=".004 1")
            if g.get("mass") == ".0001":
                g.set("pos", ".006 0 .0105")
        root.find(f"equality/joint[@joint1='feed{j}']").set(
            "polycoef", f"0 {PITCH / math.tau} 0 0 0"
        )
    for name in ("beam", "scrap0", "scrap1"):
        b = world.find(f".//body[@name='{name}']")
        xyz = b.get("pos").split()
        b.set("pos", " ".join(xyz[:2] + [".088"]))
        for g in b.findall("geom"):
            g.set("size", " ".join(g.get("size").split()[:2] + [".004"]))
            g.set("density", "7850")
    for g in root.findall("equality/connect[@body1='beam']"):
        g.set("anchor", " ".join(g.get("anchor").split()[:2] + ["-.004"]))


def dress(world):
    """Cosmetic bench features for the replay only."""
    static = dict(contype="0", conaffinity="0", mass="0")
    for x in np.arange(-0.85, 0.86, 0.1):
        for y in np.arange(-0.85, 0.86, 0.1):
            cylinder(world, [x, y, 0], [x, y, 0.00025], 0.009, STEEL, **static)
            cylinder(world, [x, y, 0], [x, y, 0.00035], 0.007, BLACK, **static)
    for j in range(2):
        x = [-0.10, 0.10][j]
        for side in [-1, 1]:
            y = 0.1552 * side
            box(world, [x, y, 0.025], [0.022, 0.0002, 0.022], BLACK, **static)
            for offset in [-0.019, 0.019]:
                box(
                    world,
                    [x + offset, y + 0.0002 * side, 0.025],
                    [0.0006, 0.00025, 0.020],
                    ".16 .20 .23 1",
                    **static,
                )
            u = x + side * 0.035
            cylinder(world, [u, 0, 0.024], [u, 0, 0.030], 0.007, STEEL, **static)
            cylinder(world, [u, 0, 0.030], [u, 0, 0.031], 0.003, BLACK, **static)
        tie = world.find("body[@name='tie']")
        box(tie, [(2 * j - 1) * 0.1402, 0, 0], [0.0002, 0.017, 0.017], BLACK, **static)
    for sign in [-1, 1]:
        for x in [-0.087, 0.087]:
            box(world, [x, 0.26 * sign, 0.007], [0.048, 0.042, 0.007], STEEL, **static)
            for s in [-1, 1]:
                cylinder(
                    world,
                    [x + s * 0.041, 0.26 * sign, 0.014],
                    [x + s * 0.041, 0.26 * sign, 0.020],
                    0.005,
                    BLACK,
                    **static,
                )
