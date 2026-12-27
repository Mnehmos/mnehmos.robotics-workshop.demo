"""An extended-reach forklift (telehandler) that carries the dual-body robot on its forks.

Four wheels, a cab beside the boom, front stabilizers, and a three-section telescoping boom
pivoted behind the rear axle. A levelling hinge at the boom tip keeps the forks flat.

Lengths are design units, like `dual_body.py`; multiply by its `SCALE` for metres. The masses
are assumptions in the range of a real machine of this size, not a product's figures.
"""

import math
import xml.etree.ElementTree as ET

from .mjcf_parts import _geom, _hazard, _joint, _plate, _robot_body, _visual

WAIST_Z = 0.98  # the robot's belt plane above the floor with the boom at its lowest

AXLES_X = (-2.00, -0.50)  # rear, front
WHEEL_Y, WHEEL_RADIUS, WHEEL_HALF_WIDTH = 0.52, 0.30, 0.11
STABILIZER_X = -0.08
STABILIZER_REACH, JACK_TRAVEL = 0.30, 0.16
DRIVE_RANGE = (-2.5, 4.7)

PIVOT = (-2.05, 1.05)  # boom hinge (x, z)
TIP = (-0.42, WAIST_Z - 0.22)  # fork carriage hinge with the boom down and in
BOOM_IN = math.hypot(TIP[0] - PIVOT[0], TIP[1] - PIVOT[1])
BOOM_DOWN = math.atan2(TIP[1] - PIVOT[1], TIP[0] - PIVOT[0])  # pitch of the lowest pose
BOOM_STAGES = {"boom_1": 1.12, "boom_2": 1.12}  # travel of each moving section
BOOM_SLACK = 0.02  # each section can draw in this much; a straight lift first shortens the boom
BOOM_SWING = 1.35


def boom_joints(reach: float, lift: float) -> dict[str, float]:
    """Joint targets that put the forks `reach` ahead of and `lift` above the lowest pose."""
    dx, dz = TIP[0] + reach - PIVOT[0], TIP[1] + lift - PIVOT[1]
    swing = math.atan2(dz, dx) - BOOM_DOWN
    out = (math.hypot(dx, dz) - BOOM_IN) / sum(BOOM_STAGES.values())
    return {
        "boom": swing,
        "level": -swing,
        **{name: out * travel for name, travel in BOOM_STAGES.items()},
    }


def add_reach_forklift(root: ET.Element, world: ET.Element) -> ET.Element:
    """Add the machine and return the levelled fork carriage (body `yoke`)."""
    carrier = ET.SubElement(world, "body", name="carrier")
    _joint(root, carrier, "drive", "slide", "1 0 0", DRIVE_RANGE, 400000, 60000, 30000, 0)
    _chassis(root, carrier)
    for x, axle in zip(AXLES_X, ("rear", "front")):
        for s, side in ((1, "left"), (-1, "right")):
            _wheel(root, carrier, f"wheel_{axle}_{side}", x, s)
    for s, side in ((1, "left"), (-1, "right")):
        _stabilizer(root, carrier, f"stabilizer_{side}", s)
    return _boom(root, carrier)


def _chassis(root: ET.Element, carrier: ET.Element) -> None:
    asset = root.find("asset")
    rear, front = AXLES_X
    middle, half = (rear + front) / 2, (front - rear) / 2
    _geom(
        carrier,
        "box",
        (middle + 0.03, 0, 0.36),
        (half + 0.36, 0.30, 0.085),
        material="frame_mat",
        mass="420",
    )
    for x in AXLES_X:
        _geom(
            carrier,
            "box",
            (x, 0, 0.30),
            (0.07, WHEEL_Y - 0.10, 0.055),
            material="black_mat",
            mass="60",
        )
    # Uprights that hold the boom hinge, and the counterweight between and behind them.
    for s in (-1, 1):
        _plate(
            asset,
            carrier,
            f"boom_post_{s}",
            ((0.44, 0.26, 0.028, PIVOT[0] + 0.06, 0.004), (1.15, 0.10, 0.028, PIVOT[0], 0.004)),
            pos=f"0 {s * 0.135} 0",
            material="hazard",
            mass="30",
        )
    _plate(
        asset,
        carrier,
        "counterweight",
        (
            (0.30, 0.13, 0.50, -2.40, 0.05),
            (0.62, 0.15, 0.52, -2.40, 0.05),
            (0.80, 0.10, 0.46, -2.37, 0.05),
        ),
        material="rack_mat",
        mass="420",
    )
    _hazard(carrier, (-2.552, -0.40, 0.46), (0, 0.10, 0), 9, (0.003, 0.05, 0.030))
    # Engine pod on the right, with louvres and a stack.
    _plate(
        asset,
        carrier,
        "engine_pod",
        (
            (0.44, 0.44, 0.145, -1.25, 0.03),
            (0.78, 0.44, 0.145, -1.25, 0.03),
            (0.86, 0.38, 0.110, -1.27, 0.03),
        ),
        pos="0 -0.33 0",
        material="hazard",
        mass="140",
    )
    for i in range(7):
        _visual(
            carrier,
            "box",
            (-1.55 + 0.09 * i, -0.477, 0.62),
            (0.022, 0.004, 0.10),
            material="black_mat",
        )
    _visual(carrier, "cylinder", (-1.60, -0.30, 0.96), (0.026, 0.12), material="chrome")
    # Cab on the left: a yellow tub, dark glass, corner posts, and a roof with a beacon.
    _plate(
        asset,
        carrier,
        "cab_tub",
        ((0.44, 0.33, 0.155, -1.25, 0.02), (0.72, 0.33, 0.155, -1.25, 0.02)),
        pos="0 0.33 0",
        material="hazard",
        mass="35",
    )
    _plate(
        asset,
        carrier,
        "cab_glass",
        ((0.72, 0.30, 0.140, -1.25, 0.02), (1.20, 0.23, 0.130, -1.29, 0.02)),
        pos="0 0.33 0",
        rgba="0.10 0.17 0.22 1",
        mass="15",
    )
    _geom(carrier, "box", (-1.29, 0.33, 1.215), (0.27, 0.160, 0.018), material="hazard", mass="10")
    for sy in (-1, 1):
        for low, high in (((-0.945), (-1.055)), ((-1.555), (-1.525))):
            _visual(
                carrier,
                "capsule",
                (0, 0, 0),
                (0.012,),
                material="black_mat",
                fromto=(low, 0.33 + sy * 0.143, 0.72, high, 0.33 + sy * 0.133, 1.20),
            )
    _visual(carrier, "cylinder", (-1.40, 0.33, 1.26), (0.030, 0.028), rgba="1 0.45 0.05 1")
    ET.SubElement(carrier, "site", name="ram_foot", pos="-1.35 0 0.46", size="0.02", group="4")


def _wheel(root: ET.Element, carrier: ET.Element, name: str, x: float, s: int) -> None:
    """A lugged tyre. It turns with the drive but does not carry the machine."""
    wheel = ET.SubElement(carrier, "body", name=name, pos=f"{x} {s * WHEEL_Y} {WHEEL_RADIUS}")
    turns = max(abs(v) for v in DRIVE_RANGE) / WHEEL_RADIUS + 0.1
    _joint(root, wheel, name, "hinge", "0 1 0", (-turns, turns), 4000, 400, 4000, 1)
    lay = f"{math.pi / 2} 0 0"
    _visual(
        wheel,
        "cylinder",
        (0, 0, 0),
        (WHEEL_RADIUS - 0.022, WHEEL_HALF_WIDTH),
        euler=lay,
        material="black_mat",
    )
    wheel[-1].set("mass", "60")
    _visual(
        wheel,
        "cylinder",
        (0, 0, 0),
        (0.165, WHEEL_HALF_WIDTH + 0.004),
        euler=lay,
        material="hazard",
    )
    _visual(
        wheel,
        "cylinder",
        (0, 0, 0),
        (0.075, WHEEL_HALF_WIDTH + 0.016),
        euler=lay,
        material="rack_mat",
    )
    for i in range(18):
        angle = i * math.tau / 18
        r = WHEEL_RADIUS - 0.018
        _visual(
            wheel,
            "box",
            (r * math.sin(angle), (-1) ** i * WHEEL_HALF_WIDTH * 0.45, r * math.cos(angle)),
            (0.022, WHEEL_HALF_WIDTH * 0.55, 0.016),
            euler=f"0 {angle} 0",
            material="black_mat",
        )
    for i in range(6):
        angle = i * math.tau / 6
        _visual(
            wheel,
            "cylinder",
            (0.115 * math.sin(angle), s * (WHEEL_HALF_WIDTH + 0.006), 0.115 * math.cos(angle)),
            (0.012, 0.006),
            euler=lay,
            material="black_mat",
        )


def _stabilizer(root: ET.Element, carrier: ET.Element, name: str, s: int) -> None:
    arm = ET.SubElement(carrier, "body", name=name, pos=f"{STABILIZER_X} {s * 0.36} 0.40")
    travel = (0, STABILIZER_REACH)
    _joint(root, arm, f"{name}_reach", "slide", f"0 {s} 0", travel, 40000, 6000, 3000, 1)
    _geom(arm, "box", (0, s * 0.10, 0), (0.045, 0.20, 0.045), material="steel", mass="15")
    _geom(arm, "box", (0, s * 0.31, 0.03), (0.060, 0.055, 0.13), material="hazard", mass="10")
    jack = ET.SubElement(arm, "body", name=f"{name}_jack", pos=f"0 {s * 0.31} 0")
    _joint(root, jack, f"{name}_jack", "slide", "0 0 -1", (0, JACK_TRAVEL), 40000, 6000, 3000, 1)
    _geom(jack, "cylinder", (0, 0, -0.09), (0.030, 0.13), material="chrome", mass="5")
    _geom(jack, "cylinder", (0, 0, -0.226), (0.085, 0.014), material="black_mat", mass="4")
    for other in (f"{name}_jack", name):
        ET.SubElement(root.find("contact"), "exclude", body1="carrier", body2=other)


def _boom(root: ET.Element, carrier: ET.Element) -> ET.Element:
    """Three nested sections and the levelled carriage, with zero at the lowest pose."""
    boom = _robot_body(carrier, "boom", (PIVOT[0], 0, PIVOT[1]), euler=f"0 {-BOOM_DOWN} 0")
    _joint(root, boom, "boom", "hinge", "0 -1 0", (0, BOOM_SWING), 1.5e6, 2.0e5, 20000, 5)
    _geom(boom, "box", (0.68, 0, 0), (0.80, 0.085, 0.115), material="hazard", mass="110")
    _visual(boom, "box", (1.45, 0, 0), (0.035, 0.092, 0.122), material="black_mat")
    _visual(
        boom, "cylinder", (0, 0, 0), (0.045, 0.17), euler=f"{math.pi / 2} 0 0", material="chrome"
    )
    ET.SubElement(boom, "site", name="ram_head", pos="0.72 0 -0.115", size="0.02", group="4")
    parent, chain = boom, ["carrier", "boom"]
    for (name, travel), (start, y, z, material, mass) in zip(
        BOOM_STAGES.items(),
        ((0.06, 0.068, 0.094, "steel", 70), (0.10, 0.052, 0.074, "frame_mat", 45)),
    ):
        section = _robot_body(parent, name, (0, 0, 0))
        _joint(
            root, section, name, "slide", "1 0 0", (-BOOM_SLACK, travel), 400000, 50000, 12000, 5
        )
        end = BOOM_IN - (0.10 if name == "boom_1" else 0.05)
        _geom(
            section,
            "box",
            ((start + end) / 2, 0, 0),
            ((end - start) / 2, y, z),
            material=material,
            mass=str(mass),
        )
        _visual(
            section, "box", (end - 0.02, 0, 0), (0.025, y + 0.006, z + 0.006), material="black_mat"
        )
        parent, chain = section, [*chain, name]

    yoke = _robot_body(parent, "yoke", (BOOM_IN, 0, 0), euler=f"0 {BOOM_DOWN} 0")
    _joint(root, yoke, "level", "hinge", "0 -1 0", (-BOOM_SWING, 0), 1.2e6, 1.2e5, 15000, 5)
    _visual(
        yoke, "cylinder", (0, 0, 0), (0.045, 0.10), euler=f"{math.pi / 2} 0 0", material="chrome"
    )
    for s in (-1, 1):
        _geom(
            yoke, "box", (0.045, s * 0.075, 0), (0.075, 0.016, 0.07), material="rack_mat", mass="6"
        )
        # Forks: a shank up the carriage and a tine under the girder.
        _geom(
            yoke, "box", (0.080, s * 0.27, 0.02), (0.016, 0.05, 0.16), material="chrome", mass="10"
        )
        _geom(
            yoke,
            "box",
            (0.32, s * 0.27, -0.108),
            (0.255, 0.05, 0.014),
            material="chrome",
            mass="12",
        )
        _visual(yoke, "box", (0.56, s * 0.27, -0.108), (0.018, 0.051, 0.015), material="hazard")
    for i, a in enumerate(chain):
        for b in [*chain[i + 1 :], "yoke"]:
            ET.SubElement(root.find("contact"), "exclude", body1=a, body2=b)

    tendons = root.find("tendon")
    if tendons is None:
        tendons = ET.SubElement(root, "tendon")
    ram = ET.SubElement(tendons, "spatial", name="lift_ram", width="0.035", rgba="0.82 0.85 0.88 1")
    for site in ("ram_foot", "ram_head"):
        ET.SubElement(ram, "site", site=site)
    return yoke
