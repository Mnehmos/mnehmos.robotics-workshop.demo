"""An indexed line for a low-profile parts-bin dolly."""

import math
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from workshop.robotics.fab import ANGLE, DARK, EXT, GOLD, STEEL, TEAL, Cell, build, check, geom
from workshop.robotics.scene import values

PITCH = 1.6
R = 0.032
BASES = np.array(
    [
        [2 * PITCH + 0.445, 0.292],
        [0, 0.75],
        [-0.53, 0.223],
        [PITCH, -0.57],
        [2 * PITCH - 0.5, -0.339],
    ]
)
RUBBER = ".032 .040 .049 1"
TREAD = ".93 .34 .08 1"
BLUE = ".11 .38 .52 1"
Z = -0.044


def chassis(body, free=False, stuck=False):
    for j, x in enumerate((-0.1, 0.1)):
        if free:
            geom(body, [x, 0, 0.025], [0.025, 0.155, 0.025], BLUE, mass="1.05")
        for k, y in enumerate((-0.113, 0.113)):
            n = 2 * j + k
            geom(body, [x, y, -0.004], [0.023, 0.023, 0.004], STEEL, mass=".06")
            for sign in (-1, 1):
                geom(body, [x, y + sign * 0.016, -0.029], [0.014, 0.002, 0.022], STEEL, mass=".02")
            wheel = ET.SubElement(body, "body", name=f"wheel{n}", pos=values([x, y, Z]))
            if free:
                ET.SubElement(
                    wheel,
                    "joint",
                    type="hinge",
                    axis="0 1 0",
                    name=f"axle{n}",
                    damping=".00015",
                    frictionloss=".001",
                    **(
                        {"range": "-.001 .001", "limited": "true", "solreflimit": ".004 1"}
                        if stuck and n == 0
                        else {}
                    ),
                )

            def drum(r, w, color, **kw):
                geom(wheel, [0, 0, 0], [r, w], color, "cylinder", euler="1.570796327 0 0", **kw)

            drum(
                R, 0.011, TREAD, mass=".105", friction=".95 .001 .0001", solref=".006 1", condim="3"
            )
            drum(0.023, 0.012, RUBBER, mass=".022")
            drum(0.011, 0.013, STEEL, mass=".012")
            for sign in (-1, 1):
                geom(wheel, [0.016, sign * 0.012, 0], [0.005, 0.0006, 0.002], GOLD, mass=".0001")


def assemble(visual=False, offset=0):
    root = build(visual, True, xml=True)
    world = root.find("worldbody")
    # Clone a second contact gripper, sharing the mesh assets.
    for block in ("default", "worldbody", "actuator", "contact", "tendon", "equality"):
        parent = root.find(block)
        for item in list(parent):
            if "p2_" in str(item.attrib):
                parent.append(
                    ET.fromstring(ET.tostring(item, encoding="unicode").replace("p2_", "p4_"))
                )
    for i, xy in enumerate(BASES):
        world.find(f"body[@name='p{i}_link0']").set("pos", values([*xy, 0]))
        geom(world, [*xy, -0.08], [0.13, 0.09, 0.08], DARK)
    world.remove(world.find("geom[@name='bench']"))
    geom(world, [2.4, 0, -0.207], [3.28, 0.83, 0.067], DARK, name="table")
    for g in list(world.findall("geom")):
        if g.get("name", "").startswith("rest"):
            x, y, z = map(float, g.get("pos").split())
            x += 2 * PITCH if y < 0 else 0
            g.set("pos", values([x, y, z]))
            geom(world, [x, y, -0.07], [0.035, 0.029, 0.07], STEEL)
        elif g.get("pos", "").endswith("0.012") or g.get("conaffinity") == "0":
            world.remove(g)
    for name in ("beam", "scrap0", "scrap1"):
        b = world.find(f"body[@name='{name}']")
        x, y, z = map(float, b.get("pos").split())
        b.set("pos", values([x, y + offset, z]))
    tie = world.find("body[@name='tie']")
    tie.set("pos", values([2 * PITCH, -0.26 - offset, 0.104]))
    sled = ET.SubElement(world, "body", name="pallet")
    ET.SubElement(sled, "joint", name="slide", type="slide", axis="1 0 0")
    geom(sled, [0, 0, -0.093], [0.214, 0.186, 0.016], BLUE, mass="8")
    for j in range(2):
        rail = world.find(f"body[@name='rail{j}']")
        world.remove(rail)
        sled.append(rail)
        for g in rail.findall("geom"):
            g.set("rgba", BLUE)
        x = (-0.1, 0.1)[j]
        geom(sled, [x, 0, -0.0385], [0.024, 0.052, 0.0385], STEEL, mass=".6")
        for sign in (-1, 1):
            geom(sled, [x + sign * 0.036, 0, -0.025], [0.010, 0.024, 0.052], GOLD, mass=".1")
    chassis(sled)
    for e in root.findall("equality/connect"):
        e.set("body2", "pallet")
    if visual:
        for y in [-0.17, 0.17]:
            geom(world, [2.4, y, -0.122], [3.25, 0.018, 0.012], STEEL)
            geom(world, [2.4, y, -0.11], [3.25, 0.004, 0.001], GOLD)
        for i in range(-6, 56):
            geom(
                world,
                [i * 0.1, 0, -0.128],
                [0.011, 0.15],
                STEEL,
                "cylinder",
                euler="1.570796327 0 0",
            )
        for j in range(3):
            geom(world, [j * PITCH, 0, -0.305], [0.656, 0.77, 0.031], BLUE)
            for x in [-0.58, 0.58]:
                for y in [-0.68, 0.68]:
                    geom(world, [j * PITCH + x, y, -0.605], [0.037, 0.037, 0.33], BLUE)
        geom(world, [2.4, 0, -0.955], [12, 12, 0.02], ".105 .14 .18 1")
    return root


class Line(Cell):
    base = BASES
    angles = [*ANGLE, 0.0]
    extensions = [*EXT, 0.0]

    def __init__(self, controller="attention", offset=0):
        self.offset = offset
        self.goal = 0.0
        self.positions = []
        self.indexing = False
        self.boundaries = []
        super().__init__(
            controller,
            True,
            model=mj.MjModel.from_xml_string(
                ET.tostring(assemble(offset=offset), encoding="unicode")
            ),
        )

    def guard(self, d):
        super().guard(d)
        if self.indexing and d is self.d:
            bodies = self.m.geom_bodyid[d.contact.geom]
            for a, b in bodies:
                if (a == 0 or b == 0) and self.m.body(max(a, b)).name in (
                    "pallet",
                    "wheel0",
                    "wheel1",
                    "wheel2",
                    "wheel3",
                    "rail0",
                    "rail1",
                ):
                    raise RuntimeError("carrier interference")

    def step(self):
        axis = self.d.joint("slide")
        self.d.qfrc_applied[self.m.joint("slide").dofadr[0]] = (
            120000 * (self.goal - axis.qpos[0]) - 2400 * axis.qvel[0]
        )
        super().step()

    def connect(self, key):
        super().connect(key)
        self.m.eq_data[self.m.equality(key).id, 3:6] -= self.d.body("pallet").xpos

    def transfer(self, station):
        self.boundaries.append(len(self.frames))
        self.stage(f"Index {station}")
        self.indexing = True
        for k in range(1000):
            u = (k + 1) / 1000
            if station == 2:
                self.index = math.pi * max(0, 1 - u * 2)

            self.goal = self.origin + PITCH * u * u * u * (10 - 15 * u + 6 * u * u)
            self.step()
        self.wait(0.6)
        self.indexing = False
        self.origin = station * PITCH
        check(abs(self.d.body("pallet").xpos[0] - self.origin) < 0.0001, "index error")
        self.verify("beam", 1)
        if station == 2:
            self.handler = 4
            self.fingers = [self.m.body("p4_" + side + "_finger").id for side in ("left", "right")]
        if station == 3:
            self.verify("tie", -1)
        self.positions.append(self.d.body("pallet").xpos[0].item())
        self.boundaries.append(len(self.frames))

    def run(self):
        report = super().run()
        report["windows"] = self.boundaries
        report["indexes_m"] = self.positions
        report["stock_offset_m"] = self.offset
        report["stations_s"] = [
            (b - a) * 0.04
            for a, b in zip([0, *self.boundaries[1:4:2]], self.boundaries[::2], strict=True)
        ]
        report["poses"] = {
            name: [*(self.d.body(name).xpos - [self.origin, 0, 0]), *self.d.body(name).xquat]
            for name in ("beam", "tie")
        }
        return report


def product(world, poses, stuck=False, load=3.0):
    body = ET.SubElement(world, "body", name="dolly", pos="0 0 .0763")
    ET.SubElement(body, "freejoint")
    chassis(body, True, stuck)
    for name, size, color, mass in (
        ("beam", [0.14, 0.020, 0.004], STEEL, 0.70336),
        ("tie", [0.14, 0.020, 0.020], TEAL, 0.64),
    ):
        p = poses[name]
        bar = ET.SubElement(body, "body", name=name, pos=values(p[:3]), quat=values(p[3:]))
        geom(bar, [0, 0, 0], size, color, mass=str(mass))
        if name == "tie":
            for x in [-0.1, 0.1]:
                geom(bar, [x, 0, 0.022], [0.015, 0.002], GOLD, "cylinder", mass=".015")
                geom(bar, [x, 0, 0.027], [0.0095, 0.008, 0.004], GOLD, mass=".02")
        else:
            for x in [-0.1, 0.1]:
                for y in [-0.02, 0.02]:
                    geom(bar, [x, y, -0.002], [0.022, 0.002, 0.002], DARK, mass=".002")
    box = ET.SubElement(world, "body", name="bin", pos="0 0 .127")
    ET.SubElement(box, "freejoint")
    orange = ".98 .38 .065 1"
    geom(
        box,
        [0, 0, 0.004],
        [0.12, 0.059, 0.004],
        orange,
        mass=str(load * 0.3),
        friction=".7 .01 .001",
    )
    for s in (-1, 1):
        geom(box, [0, s * 0.057, 0.05], [0.12, 0.002, 0.042], orange, mass=str(load * 0.05))
        geom(box, [s * 0.118, 0, 0.05], [0.002, 0.055, 0.042], orange, mass=str(load * 0.05))
        geom(box, [0, s * 0.059, 0.092], [0.122, 0.004, 0.004], GOLD, mass=str(load * 0.01))
        geom(box, [s * 0.12, 0, 0.092], [0.003, 0.056, 0.004], GOLD, mass=str(load * 0.01))
        geom(box, [0, s * 0.0595, 0.068], [0.03, 0.0008, 0.007], DARK, mass=str(load * 0.01))
        for x in [-0.106, -0.081, 0.081, 0.106]:
            geom(box, [x, s * 0.06, 0.05], [0.003, 0.001, 0.04], orange, mass=str(load * 0.005))
    for x in [-0.078, 0, 0.078]:
        geom(box, [x, 0, 0.035], [0.033, 0.027], STEEL, "cylinder", mass=str(load * 0.12))
        geom(
            box,
            [x, 0, 0.062],
            [0.017, 0.001],
            DARK,
            "cylinder",
            mass=str(load * 0.40 / 3 - load * 0.12),
        )
    return body


def qcmodel(poses, stuck=False, load=3.0):
    root = ET.Element("mujoco")
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "option", integrator="implicitfast", cone="elliptic", timestep=".002")
    world = ET.SubElement(root, "worldbody")
    geom(world, [0.55, 0, -0.03], [1.2, 0.45, 0.03], DARK)
    product(world, poses, stuck, load)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def inspect(poses, stuck=False, load=3.0):
    m = qcmodel(poses, stuck, load)
    d = mj.MjData(m)
    frames = []
    cart = d.body("dolly")
    cargo = d.body("bin")
    max_slip = 0
    for step in range(1000):
        d.xfrc_applied[cart.id, 0] = 5.0 if 150 <= step < 650 else 0
        mj.mj_step(m, d)
        check(not d.warning.number.any(), "QC physics warning")
        max_slip = max(max_slip, float(np.linalg.norm(cargo.xpos[:2] - cart.xpos[:2])))
        if step % 20 == 0:
            frames.append(d.qpos.copy())
    travel, lateral = cart.xpos[:2]
    rolling = [float(R * d.joint(f"axle{i}").qpos[0]) for i in range(4)]
    passed = bool(
        travel > 0.5
        and abs(lateral) < 0.02
        and max_slip < 0.01
        and min(rolling) > 0.9 * travel
        and max(rolling) < 1.1 * travel
        and cargo.xpos[2] > 0.12
    )
    return dict(
        load_kg=load,
        jammed=stuck,
        travel_m=float(travel),
        drift_m=float(lateral),
        slip_m=max_slip,
        wheel_travel_m=rolling,
        passed=passed,
    ), np.array(frames)


def schedule(rows):
    """Indexed transfer with no interstation queue. QC duration includes bin handling."""
    if not rows:
        raise ValueError("empty lot")
    clock = 0.0
    events = []
    for cycle in range(len(rows) + 3):
        active = []
        for station in range(4):
            index = cycle - station
            if 0 <= index < len(rows):
                row = rows[index]
                duration = (*row["stations_s"], 8.0)[station]
                active.append(dict(station=station, serial=row["serial"], work_s=duration))
        dwell = max(item["work_s"] for item in active)
        index_s = 4.6 if cycle < len(rows) + 2 else 0.0
        for item in active:
            item["idle_s"] = round(dwell - item["work_s"], 3)
        events.append(
            dict(
                start_s=round(clock, 3), dwell_s=round(dwell, 3), transfer_s=index_s, active=active
            )
        )
        clock += dwell + index_s
    means = np.mean([[*r["stations_s"], 8.0] for r in rows], axis=0)
    return dict(
        elapsed_s=round(clock, 3),
        ready=sum(r["inspection"]["passed"] for r in rows),
        units=len(rows),
        bottleneck=int(np.argmax(means)),
        mean_work_s=means.tolist(),
        steady_gross_per_h=3600 / (max(means) + 4.6),
        cycles=events,
    )
