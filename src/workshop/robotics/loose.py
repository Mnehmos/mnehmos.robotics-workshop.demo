"""Opposed Cartesian arms handle loose flange hardware in a mobile parts drawer."""

import math

import mujoco as mj
import numpy as np

Z = np.array([0.0, 0.0, 1.0])
PITCH = 0.006
DT = 0.001


def v(a):
    return " ".join(str(float(x)) for x in a)


def scene(n, seed):
    rng = np.random.default_rng(seed)
    xml = [
        """<mujoco><option timestep=".001" integrator="implicitfast"
 cone="elliptic" iterations="30" gravity="0 0 -9.81"/>
<visual><global offwidth="1280" offheight="720"/><quality shadowsize="1024" offsamples="2"/>
<headlight ambient=".48 .48 .48" diffuse=".45 .45 .45"/></visual>
<default><geom solref=".003 1" solimp=".99 .999 .0001" friction="1.2 .004 .0001"
 condim="4"/></default>
<worldbody><light pos="-.4 -.6 .95" dir=".3 .3 -1" diffuse=".7 .7 .7"/>"""
    ]
    add = xml.append
    steel = ".48 .62 .71"
    navy = ".09 .18 .24"
    gold = "1 .57 .04"
    red = ".8 .22 .06"
    slate = ".25 .36 .44"

    def geom(p, d, c=steel, t="box", extra=""):
        add(f'<geom type="{t}" pos="{v(p)}" size="{v(d)}" rgba="{c} 1" {extra}/>')

    def strip(z, c):
        # Two independent steel plates with open through bores
        for x in xs:
            for s in (-1, 1):
                geom((x + s * 0.0365, 0, z), (0.0235, 0.055, 0.005), c)
                geom((x, s * 0.034, z), (0.013, 0.021, 0.005), c)

    xs = 0.12 * (np.arange(n) - (n - 1) / 2)
    geom((0, 0, -0.5), (1.7, 1, 0.01), navy)
    strip(-0.005, red)
    strip(-0.015, slate)
    geom((0, 0.065, -0.005), (0.06 * n, 0.01, 0.05), red)
    for x in (xs[0] - 0.08, xs[-1] + 0.08):
        geom((x, 0, -0.175), (0.02, 0.055, 0.165), slate)
        geom((x, -0.26, -0.19), (0.013, 0.173, 0.012), steel)
    add(
        '<body name="drawer" pos="0 -.06 0">'
        '<joint name="rail" type="slide" axis="0 1 0" range="-.001 .061" '
        'frictionloss="4" damping="40"/>'
        '<inertial pos="0 -.21 -.06" mass="1.2" diaginertia=".04 .06 .05"/>'
    )
    # Top tray has hanging bolt pockets, lower comb supports the nut rims.
    for x in xs:
        for s in (-1, 1):
            geom((x + 0.036 * s, -0.19, -0.005), (0.024, 0.038, 0.005), navy)
            geom((x, -0.19 + s * 0.025, -0.005), (0.012, 0.013, 0.005), navy)
            geom((x + s * 0.015, -0.310, -0.147), (0.004, 0.036, 0.005), gold)
        geom((x, -0.348, -0.147), (0.060, 0.012, 0.005), navy)
        geom((x + 0.052, -0.348, -0.074), (0.006, 0.012, 0.07), navy)
    geom((0, -0.234, 0.010), (0.06 * n, 0.006, 0.022), gold)
    add("</body>")
    for i, x in enumerate(xs):
        for name, z, y, m in [("bolt", 0.008, -0.25, 0.19), ("nut", -0.134, -0.36, 0.075)]:
            dx, dy = rng.uniform(-0.00027, 0.00027, 2)
            inertia = ".00010 .00010 .000033" if name == "bolt" else ".000013 .000013 .000021"
            add(
                f'<body name="{name}{i}" pos="{v((x + dx, y + dy, z))}"><freejoint/>'
                f'<inertial pos="0 0 {-0.015 if name == "bolt" else 0}" mass="{m}" '
                f'diaginertia="{inertia}"/>'
            )
            if name == "bolt":
                geom((0, 0, 0), (0.018, 0.008), steel, "cylinder")
                geom((0, 0, -0.034), (0.0095, 0.026), steel, "cylinder")
                geom(
                    (0, 0.007, 0.0082),
                    (0.002, 0.009, 0.0004),
                    navy,
                    extra='contype="0" conaffinity="0"',
                )
            else:
                for s in (-1, 1):
                    geom((s * 0.015, 0, 0), (0.004, 0.019, 0.008), gold)
                    geom((0, s * 0.015, 0), (0.011, 0.004, 0.008), gold)
            add("</body>")
    for side, sign, col in [("top", 1, red), ("low", -1, ".02 .55 .6")]:
        add(f'<body name="{side}"><inertial pos="0 0 0" mass="1.5" diaginertia=".004 .004 .004"/>')
        for axis, key in zip(np.eye(3), "xyz"):
            add(f'<joint type="slide" name="{side}{key}" axis="{v(axis)}" />')
        add(f'<joint type="hinge" axis="0 0 1" name="{side}rot"/>')
        geom((0, 0, 0.053 * sign), (0.052, 0.019, 0.011), col)
        geom((0, 0, 0.115 * sign), (0.018, 0.055), slate, "cylinder")
        geom((0, 0, 0.082 * sign), (0.024, 0.012), col, "cylinder")
        for s in (-1, 1):
            key = side + str(s)
            add(
                f'<body name="{key}"><joint type="slide" axis="{s} 0 0" name="{key}"/>'
                '<inertial pos="0 0 0" mass=".12" diaginertia=".0001 .0001 .0001"/>'
            )
            geom((s * 0.006, 0, 0.025 * sign), (0.005, 0.010, 0.021), slate)
            geom((s * 0.005, 0, 0), (0.005, 0.011, 0.005), navy)
            add("</body>")
        add("</body>")
    return mj.MjModel.from_xml_string("".join(xml) + "</worldbody></mujoco>")


class Cell:
    def __init__(self, n=4, seed=0):
        self.n = n
        self.m = scene(n, seed)
        self.d = mj.MjData(self.m)
        self.frames = []
        self.log = []
        self.misses = 0
        self.threads = {}
        self.target = np.array([0, -0.34, 0.11, 0, 0.029, 0.029, 0, -0.19, -0.12, 0, 0.03, 0.03])
        self.d.qpos[-12:] = self.target
        self.i = 0
        self.move("Settle", 0.25)

    def touch(self, a, b):
        pair = {self.m.body(a).id, self.m.body(b).id}
        return any(set(self.m.geom_bodyid[c.geom]) == pair for c in self.d.contact)

    def pos(self, name):
        return self.d.body(name).xpos.copy()

    def step(self, label):
        d = self.d
        gain = np.tile([190000, 190000, 210000, 165, 32000, 32000], 2)
        damp = np.tile([1030, 1030, 1080, 1.65, 110, 110], 2)
        d.qfrc_applied[-12:] = gain * (self.target - d.qpos[-12:]) - d.qvel[-12:] * damp
        d.qfrc_applied[[-10, -4]] += 1.74 * 9.81
        d.xfrc_applied.fill(0)
        for i, item in self.threads.items():
            b = d.body(f"bolt{i}")
            nut = d.body(f"nut{i}")
            turn = math.atan2(b.xmat[3], b.xmat[0]) - math.atan2(nut.xmat[3], nut.xmat[0])
            item[1] += math.remainder(turn - item[0], math.tau)
            item[0] = turn
            # Mean-radius thread model. Positive advance follows measured relative rotation.
            rel = b.xpos - nut.xpos
            desired = 0.068 - item[1] * PITCH / math.tau
            force = (rel - Z * desired) * 35000 + (
                d.qvel[1 + 12 * i : 4 + 12 * i] - d.qvel[7 + 12 * i : 10 + 12 * i]
            ) * 45
            if np.linalg.norm(force) > 150:
                raise RuntimeError("thread overload")
            d.xfrc_applied[b.id, :3] = -force
            d.xfrc_applied[nut.id, :3] = force
            torque = -force[2] * PITCH / math.tau - 0.0004 * (
                d.qvel[6 + i * 12] - d.qvel[12 + i * 12]
            )
            d.xfrc_applied[b.id, 5] = torque
            d.xfrc_applied[nut.id, 5] = -torque
        mj.mj_step(self.m, d)
        if round(d.time / DT) % 20 == 0:
            # Body order is world, drawer, loose pairs, then both wrist assemblies.
            guard = self.m.body("top").id
            pairs = self.m.geom_bodyid[d.contact.geom]
            contacts = pairs[np.max(pairs, axis=1) >= guard]
            for u, w in contacts:
                other = min(u, w)
                if other in (2 + 2 * self.i, 3 + 2 * self.i):
                    continue
                if other == 1 and label in ("Push drawer", "Clear handle"):
                    continue
                raise RuntimeError(("unexpected contact", label, int(u), int(w)))
            if label in (
                "Extract",
                "Present",
                "Insert through both plates",
                "Start nut",
                "Turn bolt",
            ):
                pairs = self.m.geom_bodyid[d.contact.geom]
                for side, obj in [("top", "bolt"), ("low", "nut")]:
                    held = self.m.body(obj + str(self.i)).id
                    others = pairs[(pairs == held).any(axis=1)]
                    if not all(self.m.body(side + str(j)).id in others for j in (-1, 1)):
                        if label != "Turn bolt":
                            raise RuntimeError((self.i, label, "lost grip", side, d.time))
                        self.misses += 1
            self.frames.append((d.time, self.i, label, d.qpos.copy()))

    def move(self, label, duration, top=None, low=None):
        prev = self.target.copy()
        goal = prev.copy()
        for j, t in [(0, top), (6, low)]:
            if t is not None:
                goal[j : j + 6] = [*t, t[-1]]
        for k in range(round(duration / DT)):
            u = (k + 1) / round(duration / DT)
            self.target = prev + (goal - prev) * u * u * (3 - 2 * u)
            self.step(label)

    def run(self, turns=5.4, offset=0.0):
        M = self.move
        M("Reach drawer", 0.45, [0, -0.34, 0.013, 0, 0.024])
        M("Push drawer", 0.75, [0, -0.245, 0.013, 0, 0.024])
        M("Clear handle", 0.3, [0, -0.27, 0.11, 0, 0.024])
        feed = self.d.qpos[0]
        if abs(feed - 0.060) > 0.002:
            raise RuntimeError(("feed", feed))
        for i in range(self.n):
            self.i = i
            x = 0.12 * (i - (self.n - 1) / 2)
            b = f"bolt{i}"
            n = f"nut{i}"

            M("Find pair", 0.85, [x, -0.19, 0.11, 0, 0.027], [x, -0.19, -0.120, 0, 0.028])
            M(
                "Reach loose hardware",
                0.52,
                [x, -0.19, 0.008, 0, 0.027],
                [x, -0.30, -0.134, 0, 0.028],
            )
            M("Pinch", 0.25, [x, -0.19, 0.008, 0, 0.0171], [x, -0.30, -0.134, 0, 0.0181])
            for side, obj in [("top", b), ("low", n)]:
                if not all(self.touch(side + str(s), obj) for s in (-1, 1)):
                    raise RuntimeError("miss " + obj)
            M("Extract", 0.66, [x, -0.19, 0.104, 0, 0.0171], [x, -0.30, -0.12, 0, 0.0181])
            M("Present", 1.45, [x, 0, 0.104, 0, 0.0171], [x, 0, -0.12, 0, 0.0181])
            M(
                "Insert through both plates",
                0.85,
                [x, 0, 0.008, 0, 0.0171],
                [x, 0, -0.068, 0, 0.0181],
            )
            M("Start nut", 0.42, low=[x + offset, 0, -0.060, 0, 0.0181])
            p = self.pos(b)
            q = self.pos(n)
            if (
                np.linalg.norm(p[:2] - [x, 0]) > 0.002
                or np.linalg.norm(p[:2] - q[:2]) > 0.0014
                or abs(p[2] - 0.008) > 0.001
                or abs(p[2] - q[2] - 0.068) > 0.001
            ):
                raise RuntimeError(("misalignment", p, q))
            B = self.d.body(b)
            N = self.d.body(n)
            self.threads[i] = [
                math.atan2(B.xmat[3], B.xmat[0]) - math.atan2(N.xmat[3], N.xmat[0]),
                0.0,
            ]
            M("Turn bolt", 3.6, [x, 0, 0.008, math.tau * turns, 0.0171], [x, 0, -0.028, 0, 0.0181])
            if not 5.32 < self.threads[i][1] / math.tau < 5.65:
                raise RuntimeError("insufficient rotation")
            M("Unclamp", 0.2, [x, 0, 0.008, math.tau * turns, 0.03], [x, 0, -0.028, 0, 0.030])
            M("Withdraw", 0.64, [x, 0, 0.104, math.tau * turns, 0.03], [x, 0, -0.120, 0, 0.030])
            M("Reset spindle", 1.35, [x, -0.19, 0.104, 0, 0.03], [x, -0.19, -0.120, 0, 0.03])
            self.log.append(
                dict(
                    pair=i + 1, entry_error_mm=round(float(np.linalg.norm(p[:2] - q[:2]) * 1000), 4)
                )
            )
            self.verify()
        M("Inspect all joints", 1.0)
        self.verify()
        return dict(
            misses=self.misses,
            stroke_mm=round(float(feed) * 1000, 3),
            pairs=self.log,
            seconds=round(self.d.time, 3),
        )

    def verify(self):
        for j, item in enumerate(self.log):
            b = f"bolt{j}"
            n = f"nut{j}"
            p = self.pos(b)
            q = self.pos(n)
            x = 0.12 * (j - (self.n - 1) / 2)
            turns = self.threads[j][1] / math.tau
            if not (
                5.31 < turns < 5.65
                and np.linalg.norm(p - [x, 0, 0.008]) < 0.002
                and np.linalg.norm(q - [x, 0, -0.028]) < 0.002
                and self.touch(b, "world")
                and self.touch(n, "world")
                and np.linalg.norm(self.d.qvel[1 + 12 * j : 13 + 12 * j]) < 0.04
            ):
                raise RuntimeError(
                    ("unseated", j, p, q, turns, self.d.qvel[1 + 12 * j : 13 + 12 * j])
                )
            item["turns"] = round(turns, 4)
            item["advance_mm"] = round(float((0.068 - (p[2] - q[2])) * 1000), 3)
