"""Four-Panda skid fabrication. Process surrogates in a shared MuJoCo world."""

import math
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from workshop.robotics.adapter import HOME, MotionError, MujocoAdapter, _min_jerk
from workshop.robotics.relay import Layout, station_xml
from workshop.robotics.scene import values
from workshop.robotics.tooling import TURN, dress, equip

BASE = np.array([[0.585, -0.085], [0, 0.655], [-0.57, 0], [0, -0.57]])
ANGLE = [math.pi, -math.pi / 2, 0, math.pi / 2]
EXT = [0.091, 0.106, 0, 0.141]
STEEL = ".47 .56 .66 1"
DARK = ".095 .135 .18 1"
GOLD = ".97 .51 .11 1"
TEAL = ".04 .65 .65 1"
COPPER = ".87 .33 .13 1"
X = (-0.10, 0.10)


def geom(body, pos, size, color=STEEL, kind="box", **kw):
    return ET.SubElement(
        body, "geom", type=kind, pos=values(pos), size=values(size), rgba=color, **kw
    )


def build(visual=False, tooled=False, *, xml=False):
    root = station_xml(Layout(4, 1.18), visual)
    world = root.find("worldbody")
    eq = root.find("equality")
    world.find("geom[@name='bench']").attrib.update(size="1 1 .04", rgba=".14 .18 .23 1")
    for i, base in enumerate(BASE):
        world.find(f"body[@name='p{i}_link0']").attrib.update(
            pos=values([*base, 0]), euler=values([0, 0, ANGLE[i]])
        )
        hand = world.find(f".//body[@name='p{i}_hand']")
        color = [GOLD, TEAL, STEEL, COPPER][i]
        if i != 2:
            for z, r, h, c in [
                (0.102, 0.021, 0.035, DARK),
                (0.137, 0.026, 0.021, color),
                (0.161, 0.018, 0.007, STEEL),
                (0.179, 0.011, 0.011, DARK),
            ]:
                geom(hand, [0, 0, z], [r, h], c, "cylinder", mass=".025")
            tip = 0.1029 + EXT[i]
            geom(
                hand,
                [0, 0, (0.190 + tip) / 2],
                [0.016 if i == 0 else 0.004, (tip - 0.190) / 2],
                STEEL if i == 0 else COPPER,
                "cylinder",
                mass=".008",
            )
            ET.SubElement(hand, "site", name=f"tip{i}", pos=values([0, 0, tip]), size=".001")
        if visual:
            geom(
                world,
                [*base, 0.003],
                [0.112, 0.003],
                color,
                "cylinder",
                contype="0",
                conaffinity="0",
            )
    for y in [-0.26, 0.26]:
        for x in [-0.087, 0.087]:
            geom(world, [x, y, 0.042], [0.035, 0.029, 0.042], DARK, name=f"rest{x}_{y}")

    def strip(parent, y, z, hh, x0, x1, hy, col, name, holes):
        def block(a, b, cy, w):
            geom(
                parent,
                [(a + b) / 2, cy, z],
                [(b - a) / 2, w, hh],
                col,
                density="550",
                friction="1.4 .01 .002",
                solref=".004 1",
                condim="4",
                name=name + str(len(parent)),
            )

        for x in holes:
            block(x0, x - 0.010, y, hy)
            for side in [-1, 1]:
                block(x - 0.010, x + 0.010, y + side * (hy + 0.010) / 2, (hy - 0.010) / 2)
            x0 = x + 0.010
        block(x0, x1, y, hy)

    for j, x in enumerate(X):
        rail = ET.SubElement(world, "body", name=f"rail{j}", pos=values([x, 0, 0]))
        strip(rail, -0.085, 0.025, 0.025, -0.025, 0.025, 0.025, STEEL, "base" + str(j), [0])
        for a, b in [(-0.155, -0.11), (-0.06, 0.155)]:
            geom(rail, [0, (a + b) / 2, 0.025], [0.025, (b - a) / 2, 0.025], STEEL)
        for s in [-1, 1]:
            geom(world, [x + s * 0.035, 0, 0.012], [0.009, 0.024, 0.012], GOLD)
    for name, y in [("beam", 0.26), ("tie", -0.26)]:
        body = ET.SubElement(world, "body", name=name, pos=values([0, y, 0.104]))
        ET.SubElement(body, "freejoint")
        strip(
            body,
            0,
            0,
            0.020,
            -0.14,
            0.14,
            0.02,
            TEAL if name == "tie" else STEEL,
            name,
            X if name == "tie" else [],
        )
        if name == "beam":
            for j, side in enumerate([-1, 1]):
                scrap = ET.SubElement(
                    world, "body", name=f"scrap{j}", pos=values([side * 0.17, y, 0.104])
                )
                ET.SubElement(scrap, "freejoint")
                geom(scrap, [0, 0, 0], [0.0299, 0.02, 0.02], STEEL, density="550")
                ET.SubElement(
                    eq, "weld", name=f"stock{j}", body1="beam", body2=f"scrap{j}", solref=".004 1"
                )
                for k in [-1, 1]:
                    ET.SubElement(
                        eq,
                        "connect",
                        name=f"join{j}_{k}",
                        body1="beam",
                        anchor=values([X[j] + 0.019 * k, -0.02, -0.02]),
                        active="false",
                        solref=".004 1",
                    )
                    ET.SubElement(
                        eq,
                        "connect",
                        name=f"joinRear{j}_{k}",
                        body1="beam",
                        anchor=values([X[j] + 0.019 * k, 0.02, -0.02]),
                        active="false",
                        solref=".004 1",
                    )
        else:
            for j, x in enumerate(X):
                bolt = ET.SubElement(body, "body", name=f"bolt{j}", pos=values([x, 0, 0.036]))
                ET.SubElement(
                    bolt,
                    "joint",
                    type="slide",
                    axis="0 0 -1",
                    name=f"feed{j}",
                    range="0 .016",
                    damping="1",
                    solreflimit=".004 1",
                    solimplimit=".999 .999 .001",
                )
                ET.SubElement(
                    bolt,
                    "joint",
                    type="hinge",
                    axis="0 0 -1",
                    name=f"spin{j}",
                    damping=".001",
                    armature=".00002",
                    frictionloss=".003",
                )
                ET.SubElement(eq, "joint", name=f"lock{j}", joint1=f"spin{j}", solref=".004 1")
                ET.SubElement(
                    eq,
                    "joint",
                    joint1=f"feed{j}",
                    joint2=f"spin{j}",
                    polycoef=f"0 {0.016 / (8 * math.pi)} 0 0 0",
                    solref=".004 1",
                    solimp=".999 .999 .001",
                )
                geom(bolt, [0, 0, -0.0275], [0.006, 0.0275], STEEL, "cylinder", mass=".018")
                geom(
                    bolt,
                    [0, 0, 0.0015],
                    [0.015, 0.0015],
                    GOLD,
                    "cylinder",
                    mass=".008",
                    solref=".004 1",
                )
                for a in range(3):
                    geom(
                        bolt,
                        [0, 0, 0.008],
                        [0.010, 0.00577, 0.005],
                        GOLD,
                        euler=values([0, 0, a * math.pi / 3]),
                        mass=".003",
                    )
                geom(bolt, [0.006, 0, 0.013], [0.003, 0.001, 0.0004], DARK, mass=".0001")
                ET.SubElement(
                    eq,
                    "connect",
                    name=f"thread{j}",
                    body1=f"bolt{j}",
                    anchor="0 0 -.052",
                    active="false",
                    solref=".004 1",
                    solimp=".999 .999 .001",
                )
    if visual:
        for i in range(-9, 10):
            for axis in [0, 1]:
                p = [0, 0, 0.0001]
                p[axis] = i * 0.10
                size = [0.97, 0.97, 0.0001]
                size[axis] = 0.00055
                geom(world, p, size, ".24 .31 .37 1", contype="0", conaffinity="0")
        for x in [-0.3, 0.3]:
            for y in [-0.37, 0.37]:
                geom(
                    world, [x, y, 0.001], [0.055, 0.004, 0.001], GOLD, contype="0", conaffinity="0"
                )
    if tooled:
        equip(root)
    if xml:
        return root
    if tooled and visual:
        dress(world)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def check(cond, msg):
    if not cond:
        raise MotionError(msg)


class Cell:
    base = BASE
    angles = ANGLE
    extensions = EXT
    origin = 0.0
    handler = 2

    def __init__(self, controller="attention", tooled=False, *, model=None):
        self.tooled = tooled
        self.index = 0.0
        self.reindex = False
        self.pass_line = None
        self.runout = []
        self.gaps = []
        self.drives = []
        self.engage = None
        self.touch = 0
        self.contacts = []
        self.solver = MujocoAdapter(0, scene="002", controller=controller)
        self.m = m = build(tooled=tooled) if model is None else model
        count = len(self.base)
        self.d = d = mj.MjData(m)
        self.s = mj.MjData(m)
        self.ctrl = d.ctrl.reshape(count, 8)
        self.park = self.solver.solve_ik([0.225, 0, 0.37], start=HOME, allow_fallback=False)
        self.ctrl[:, :7] = self.park
        self.ctrl[:, 7] = 255
        self.offsets = [m.joint(f"p{i}_joint1").qposadr[0] for i in range(count)]
        for adr in self.offsets:
            d.qpos[adr : adr + 9] = np.r_[self.park, 0.04, 0.04]
        self.ids = [
            m.site(f"tip{i}" if i not in (2, 4) else f"p{i}_grasp").id for i in range(count)
        ]
        self.arm = np.array(
            [m.body(i).name.startswith(("p0_", "p1_", "p2_", "p3_", "p4_")) for i in range(m.nbody)]
        )
        self.fingers = [m.body("p2_" + side + "_finger").id for side in ("left", "right")]
        self.phase = "Ready"
        self.held = None
        self.tick = 0
        self.frames = []
        self.log = []
        self.progress = 0
        self.drive = None
        self.paths = []
        self.depths = []
        self.errors = []
        self.turns = []
        self.cut = 0
        self.seams = 0
        self.bolts = 0
        mj.mj_forward(m, d)
        self.wait(0.25)

    def guard(self, d):
        pairs = self.m.geom_bodyid[d.contact.geom]
        for a, b in pairs[self.arm[pairs].any(axis=1)]:
            if (
                self.held
                and (a in self.fingers or b in self.fingers)
                and self.m.body(self.held).id in (a, b)
            ):
                continue
            if self.engage is not None and {a, b} == {
                self.m.body("p0_socket").id,
                self.m.body(f"bolt{self.engage}").id,
            }:
                if d is self.d:
                    self.touch += 1
                continue
            raise MotionError(f"{self.phase} contact {self.m.body(a).name} / {self.m.body(b).name}")

    def step(self):
        d = self.d
        if self.tooled:
            axis = d.joint("index")
            d.qfrc_applied[self.m.joint("index").dofadr[0]] = np.clip(
                7 * (self.index - axis.qpos[0]) - 0.28 * axis.qvel[0], -1, 1
            )
            spindle = d.joint("spindle")
            speed = 0.0
            if self.reindex:
                speed = -22 * math.remainder(spindle.qpos[0], math.pi / 3)
            if self.drive is not None:
                bolt = d.joint(f"spin{self.drive}")
                speed = np.clip((TURN * math.tau - bolt.qpos[0]) * 22, 0, 13)
                pos = d.body(f"bolt{self.drive}").xpos
                gap = d.site_xpos[self.ids[0]] - pos
                check(
                    np.linalg.norm(gap[:2]) < 0.0015 and 0.003 < gap[2] < 0.009, "socket alignment"
                )
            d.qfrc_applied[self.m.joint("spindle").dofadr[0]] = np.clip(
                0.009 * (speed - spindle.qvel[0]), -0.085, 0.085
            )
        elif self.drive is not None:
            j = self.drive
            z = d.body(f"bolt{j}").xpos
            check(np.linalg.norm(z + [0, 0, 0.016] - d.site_xpos[self.ids[0]]) < 0.004, "alignment")
            spin = d.joint(f"spin{j}")
            d.qfrc_applied[self.m.joint(f"spin{j}").dofadr[0]] = np.clip(
                0.008 * (min(12.0, max(0.0, (8 * math.pi - spin.qpos[0]) * 25)) - spin.qvel[0])
                + 0.003,
                -0.10,
                0.10,
            )
        mj.mj_step(self.m, d, nstep=2)
        self.guard(d)
        if self.pass_line is not None:
            i, a, v = self.pass_line
            tip = d.site_xpos[self.ids[i]]
            along = np.clip((tip - a) @ v / (v @ v), 0, 1)
            self.runout.append(float(np.linalg.norm(tip - a - v * along)))
            if i == 1:
                self.gaps.append(float(tip[2] - d.body("beam").xpos[2] - 0.004))
                check(0.001 < self.gaps[-1] < 0.005, "plasma clearance")
            else:
                direction = d.site("wire").xpos - tip
                angle = math.degrees(math.atan2(direction[1], direction[2]))
                check(abs(angle - (45 if a[1] > 0.085 else -45)) < 2, "MIG approach")
            check(self.runout[-1] < 0.0015, "pass deviation")
        check(not d.warning.number.any(), "physics warning")
        if self.tick % 10 == 0:
            self.frames.append(
                (d.qpos.copy(), [self.phase, self.progress, self.cut, self.seams, self.bolts])
            )
        self.tick += 1

    def wait(self, t):
        for _ in range(round(t / 0.004)):
            self.step()

    def move(self, i, point=None, duration=0.5, settle=0.30):
        start = self.ctrl[i, :7].copy()
        if point is None:
            q = self.park.copy()
            if i == 3 and len(self.base) == 4:
                q[0] = -1.25
        else:
            point = np.array(point, dtype=float) + [self.origin, 0, 0]
            c, s = math.cos(self.angles[i]), math.sin(self.angles[i])
            p = np.array([[c, s], [-s, c]]) @ (np.array(point[:2]) - self.base[i])
            q = self.solver.solve_ik(
                [*p, point[2] + self.extensions[i]], start=start, allow_fallback=False
            )
        delta = q - start
        span = max(abs(delta))
        adr0 = self.offsets[i]
        jid = self.m.joint(f"p{i}_joint1").id
        lim = self.m.jnt_range[jid : jid + 7]
        check(np.isfinite(q).all() and np.all((lim[:, 0] <= q) & (q <= lim[:, 1])), "limits")
        self.s.qpos[:] = self.d.qpos
        carrying = self.held and self.ctrl[self.handler, 7] == 0
        if carrying:
            site = self.ids[self.handler]
            rot = self.d.site_xmat[site].reshape(3, 3)
            offset = rot.T @ (self.d.body(self.held).xpos - self.d.site_xpos[site])
            rel = rot.T @ self.d.body(self.held).xmat.reshape(3, 3)
            adr = self.m.jnt_qposadr[self.m.body(self.held).jntadr[0]]
        for u in np.linspace(0, 1, 2 + math.ceil(span / 0.025)):
            self.s.qpos[adr0 : adr0 + 7] = start + u * delta
            if carrying:
                mj.mj_kinematics(self.m, self.s)
                mat = self.s.site_xmat[site].reshape(3, 3)
                self.s.qpos[adr : adr + 3] = self.s.site_xpos[site] + mat @ offset
                mj.mju_mat2Quat(self.s.qpos[adr + 3 : adr + 7], (mat @ rel).ravel())
            mj.mj_fwdPosition(self.m, self.s)
            self.guard(self.s)
        n = math.ceil(max(duration, 1.875 * span / 1.3, math.sqrt(5.78 * span / 8)) / 0.004)
        for k in range(n):
            u = (k + 1) / n
            self.ctrl[i, :7] = start + delta * (u if self.pass_line is not None else _min_jerk(u))
            self.step()
        self.wait(settle)
        if point is not None:
            err = np.linalg.norm(self.d.site_xpos[self.ids[i]] - point)
            if "LIVE" in self.phase:
                self.errors.append(float(err))
            check(err < 0.0025, f"{point} tip error {err}")

    def stage(self, title):
        self.phase = title
        self.progress = 0
        print(round(self.d.time, 2), title, flush=True)
        self.log.append([round(self.d.time, 3), title])

    def trace(self, i, a, b):
        self.move(i, [*a[:2], 0.21])
        self.move(i, [*a[:2], a[2] + 0.035])
        self.move(i, a)
        self.phase += "  /  LIVE"
        if self.tooled:
            self.pass_line = i, np.array(a) + [self.origin, 0, 0], np.subtract(b, a)
        for k, point in enumerate(np.linspace(a, b, 11)):
            self.progress = k / 10
            if self.tooled:
                self.move(i, point, 0.20 if i == 1 else 0.32, 0.22 if k == 10 else 0)
            else:
                self.move(i, point, 0.08, 0.048)
        self.pass_line = None
        check(len(self.errors) == 11 * (len(self.paths) + 1), "incomplete process pass")
        self.paths.append(
            dict(pass_name=self.phase.split("  /")[0], start=a, end=b, errors_m=self.errors[-11:])
        )
        self.phase = self.phase.split("  /")[0]
        self.progress = 0
        self.move(i, [*b[:2], b[2] + 0.035])
        self.move(i, [*b[:2], 0.205])

    def connect(self, key):
        idx = self.m.equality(key).id
        body = self.m.eq_obj1id[idx]
        anchor = self.m.eq_data[idx, :3]
        self.m.eq_data[idx, 3:6] = self.d.xpos[body] + self.d.xmat[body].reshape(3, 3) @ anchor
        self.d.eq_active[idx] = 1

    def grasp(self, name):
        pair = self.m.geom_bodyid[self.d.contact.geom]
        check(
            all(any(f in ab and self.m.body(name).id in ab for ab in pair) for f in self.fingers),
            "grasp lost",
        )

    def place(self, name, sign):
        self.stage("Fit rear crossmember" if sign == 1 else "Fit bolted crossmember")
        y = sign * 0.26
        self.move(self.handler, [0, y, 0.216])
        self.held = name
        self.move(self.handler, [0, y, 0.091 if self.tooled and sign == 1 else 0.107])
        self.ctrl[self.handler, 7] = 0
        self.wait(0.45)
        self.grasp(name)
        self.move(self.handler, [0, y, 0.209])
        self.grasp(name)
        check(self.d.body(name).xpos[2] > 0.18, "no lift")
        self.move(self.handler, [0, sign * 0.085, 0.207])
        self.grasp(name)
        self.move(self.handler, [0, sign * 0.085, 0.060 if self.tooled and sign == 1 else 0.075])
        self.grasp(name)
        self.ctrl[self.handler, 7] = 255
        self.wait(0.3)
        self.held = None
        self.move(self.handler, [0, sign * 0.085, 0.21])
        self.move(self.handler)
        self.verify(name, sign)

    def verify(self, name, sign):
        pose = self.d.body(name)
        print(name, pose.xpos, pose.xquat, flush=True)
        pairs = self.m.geom_bodyid[self.d.contact.geom]
        check(
            all(
                any(self.m.body(f"rail{j}").id in ab and self.m.body(name).id in ab for ab in pairs)
                for j in range(2)
            ),
            "support",
        )
        check(
            np.linalg.norm(
                pose.xpos
                - [self.origin, 0.085 * sign, 0.054 if self.tooled and sign == 1 else 0.07]
            )
            < 0.003
            and abs(pose.xquat[0]) > 0.9999
            and np.linalg.norm(pose.cvel) < 0.015,
            "fit",
        )

    def tighten(self, j, x):
        self.move(0, [x, -0.085, 0.135])
        self.reindex = True
        self.wait(0.42)
        self.reindex = False
        check(
            abs(math.remainder(self.d.joint("spindle").qpos[0], math.pi / 3)) < 0.012, "hex phase"
        )
        self.engage = j
        self.touch = 0
        self.move(0, [x, -0.085, 0.111])
        check(abs(self.d.joint(f"spin{j}").qpos[0]) < 0.01, "uncommanded rotation")
        initial = self.d.joint("spindle").qpos[0]
        self.touch = 0
        self.d.eq_active[self.m.equality(f"lock{j}").id] = 0
        self.drive = j
        for k in range(61):
            self.progress = (k + 1) / 61

            self.move(0, [x, -0.085, 0.111 - self.d.joint(f"feed{j}").qpos[0]], 0.08, 0.012)
        self.drives.append(float((self.d.joint("spindle").qpos[0] - initial) / math.tau))
        self.contacts.append(self.touch)
        check(self.touch > 20, "no socket contact")

    def transfer(self, station):
        pass

    def run(self):
        for j, x in enumerate([-0.14, 0.14]):
            self.stage(f"Trim stock   {j + 1} of 2")
            z = 0.095 if self.tooled else 0.127
            self.trace(1, [x, 0.237, z], [x, 0.283, z])
            self.d.eq_active[self.m.equality(f"stock{j}").id] = 0
            self.cut += 1
            self.wait(0.45)
            check(self.d.body(f"scrap{j}").xpos[2] < 0.045, "scrap retained")
        self.move(1)
        self.place("beam", 1)
        self.transfer(1)
        for j, x in enumerate(X):
            self.stage(f"Weld near edge   {j + 1} of 2")
            self.trace(
                3,
                [x - 0.022, (0.062 if self.tooled else 0.058), 0.054],
                [x + 0.022, (0.062 if self.tooled else 0.058), 0.054],
            )
            for s in [-1, 1]:
                self.connect(f"join{j}_{s}")
            self.seams += 1
        if self.tooled:
            self.stage("Index MIG neck")
            for angle in np.linspace(0, math.pi, 350):
                self.index = angle
                self.step()
            self.wait(0.4)
            check(abs(self.d.joint("index").qpos[0] - math.pi) < 0.005, "index")
        for j, x in enumerate(X):
            self.stage(f"Weld far edge   {j + 1} of 2")
            self.trace(
                3,
                [x - 0.022, (0.108 if self.tooled else 0.112), 0.054],
                [x + 0.022, (0.108 if self.tooled else 0.112), 0.054],
            )
            for s in [-1, 1]:
                self.connect(f"joinRear{j}_{s}")
            self.seams += 1
        self.move(3, [0, -0.31, 0.23])
        self.move(3)
        self.transfer(2)
        self.place("tie", -1)
        for j, x in enumerate(X):
            self.stage(f"Drive captive bolt   {j + 1} of 2")
            self.move(0, [x, -0.085, 0.20])
            if self.tooled:
                self.tighten(j, x)
            else:
                self.move(0, [x, -0.085, 0.122 - self.d.joint(f"feed{j}").qpos[0]])
                check(abs(self.d.joint(f"spin{j}").qpos[0]) < 0.01, "uncommanded rotation")
                self.d.eq_active[self.m.equality(f"lock{j}").id] = 0
                self.drive = j
                for k in range(30):
                    self.progress = (k + 1) / 30
                    self.move(0, [x, -0.085, 0.122 - self.d.joint(f"feed{j}").qpos[0]], 0.08, 0.012)
                    z = self.d.body(f"bolt{j}").xpos
                    check(
                        np.linalg.norm(z + np.array([0, 0, 0.016]) - self.d.site_xpos[self.ids[0]])
                        < 0.004,
                        "socket disengaged",
                    )
            self.drive = None
            self.d.qfrc_applied[:] = 0
            print("feed", self.d.joint(f"feed{j}").qpos, self.d.joint(f"spin{j}").qpos)
            check(abs(self.d.joint(f"feed{j}").qpos[0] - 0.016) < 0.0005, "bolt depth")
            turns = self.d.joint(f"spin{j}").qpos[0] / math.tau
            check(abs(turns - (TURN if self.tooled else 4)) < 0.035, "rotation")
            self.depths.append(float(self.d.joint(f"feed{j}").qpos[0]))
            self.turns.append(float(turns))
            self.connect(f"thread{j}")
            lock = self.m.equality(f"lock{j}").id
            self.m.eq_data[lock, 0] = turns * math.tau
            self.d.eq_active[lock] = 1
            self.bolts += 1
            if self.tooled:
                self.move(0, [x, -0.085, 0.129])
                self.engage = None
            self.move(0, [x, -0.085, 0.21])
        self.move(0)
        self.stage("Assembly check")
        self.wait(0.45)
        self.verify("beam", 1)
        self.verify("tie", -1)

        self.stage("Joint retention test")
        self.results = {}
        for name, key in [("beam", "join"), ("tie", "thread")]:
            target = self.m.body(name).id
            out = []
            for connected in [True, False]:
                test = mj.MjData(self.m)
                mj.mj_copyData(test, self.m, self.d)
                if not connected:
                    for k in range(self.m.neq):
                        if self.m.equality(k).name.startswith(key):
                            test.eq_active[k] = 0
                test.xfrc_applied[target, 2] = 10
                rise = []
                for _ in range(40 if self.tooled else 20):
                    mj.mj_step(self.m, test)
                    rise.append(float(test.xpos[target, 2] - self.d.xpos[target, 2]))
                check(not test.warning.number.any(), "test instability")
                out.append(max(rise))
            print(name, "peak rise m", out)
            self.results[name] = out
            check(out[0] < 0.001 and out[1] > 0.005, "retention contrast")
        self.wait(0.75)
        self.transfer(3)
        self.stage("Frame complete")
        self.wait(1)
        return dict(
            controller=self.solver.controller,
            tooled=self.tooled,
            contact_samples=self.contacts,
            spindle_turns=self.drives,
            pass_checks=len(self.runout),
            max_path_deviation_m=max(self.runout, default=None),
            plasma_gap_m=[min(self.gaps), max(self.gaps)] if self.gaps else [],
            elapsed_s=round(self.d.time, 3),
            turns=self.turns,
            peak_rise_m=self.results,
            max_sample_error_m=max(self.errors),
            samples=len(self.errors),
            cuts=self.cut,
            seams=self.seams,
            bolts=self.bolts,
            paths=self.paths,
            depths_m=self.depths,
            fallback_count=self.solver.ik_fallbacks,
            events=self.log,
        )
