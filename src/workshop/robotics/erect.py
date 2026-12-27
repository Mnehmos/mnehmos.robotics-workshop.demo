"""Force-driven feed trays at the eave of the existing forklift roof job. SI units."""

import math
import xml.etree.ElementTree as ET

import numpy as np

from .dual_body import CENTRELINE_X_M, SEATS_M
from .dual_body_control import DualBodyError
from .mjcf_parts import _geom, _visual

ENDS = ("a_left_clamp", "b_right_clamp")
SIDES = (-1, 1)
X = CENTRELINE_X_M - SEATS_M[0][0]
Z = SEATS_M[0][1]


def hardware(root, world):
    beam = world.find("body[@name='beam']")

    def plate(parent, cx, y, z, half, mat):
        for sign in SIDES:
            _geom(
                parent,
                "box",
                (cx + sign * (0.015 + half) / 2, y, z),
                ((half - 0.015) / 2, 0.04, 0.006),
                priority="1",
                friction=".12 .0004 .0001",
                material=mat,
                mass=".08",
            )
            _geom(
                parent,
                "box",
                (cx, y + sign * 0.0275, z),
                (0.015, 0.0125, 0.006),
                priority="1",
                friction=".12 .0004 .0001",
                material=mat,
                mass=".05",
            )

    for e, name in enumerate(ENDS):
        y = (1 - 2 * e) * 2.25
        for j, s in enumerate(SIDES):
            tag = f"{e}{j}"
            cx = X + s * 0.115
            plate(beam, s * 0.115, y, -0.094, 0.065, "primer")
            seat = ET.SubElement(world, "body", name="base" + tag, pos=f"{cx} {y} {Z}")
            plate(seat, 0, 0, -0.006, 0.065, "steel")
            _geom(seat, "box", (s * 0.115, 0, 0.0005), (0.049, 0.040, 0.0125), material="frame_mat")
            dx = cx + s * 0.106
            box = ET.SubElement(world, "body", name="tray" + tag, pos=f"{dx} {y} {Z}")
            ET.SubElement(
                box,
                "joint",
                name="travel" + tag,
                type="slide",
                axis=f"{-s} 0 0",
                range="0 .106",
                damping="9",
                frictionloss="2",
                solreflimit=".004 1",
            )
            for a in SIDES:
                for h, w, hh in [(0.053, 0.01915, 0.036), (-0.023, 0.020, 0.010)]:
                    for i in (0, 1):
                        _geom(
                            box,
                            "box",
                            (a * (w + 0.002) * i, a * (w + 0.002) * (1 - i), h),
                            (0.002, w, hh) if i else (w, 0.002, hh),
                            material="hazard",
                            mass=".025",
                            friction=".08 .0001 .0001",
                            priority="2",
                            solref=".004 1",
                        )
                _geom(
                    box,
                    "box",
                    (0, a * 0.016, -0.035),
                    (0.019, 0.004, 0.002),
                    material="steel",
                    mass=".015",
                )
                _visual(box, "box", (0, a * 0.044, 0.016), (0.005, 0.002, 0.052), material="hazard")
                for h in (0.055, -0.025):
                    _visual(box, "box", (0, a * 0.033, h), (0.005, 0.011, 0.004), material="steel")
            b = ET.SubElement(world, "body", name="bolt" + tag, pos=f"{dx} {y} {Z + 0.071}")
            ET.SubElement(b, "freejoint", name="bolt" + tag)
            _geom(
                b,
                "cylinder",
                (0, 0, -0.0335),
                (0.009, 0.0245),
                mass=".095",
                material="steel",
                solref=".004 1",
            )
            _geom(
                b,
                "cylinder",
                (0, 0, 0),
                (0.019, 0.009),
                mass=".09",
                rgba=".85 .39 .09 1",
                solref=".004 1",
            )
            _visual(b, "box", (0.01, 0, 0.009), (0.008, 0.002, 0.0005), material="steel")
            n = ET.SubElement(world, "body", name="nut" + tag, pos=f"{dx} {y} {Z - 0.023}")
            ET.SubElement(n, "freejoint", name="nut" + tag)
            for a in SIDES:
                _geom(
                    n,
                    "box",
                    (a * 0.015, 0, 0),
                    (0.004, 0.019, 0.010),
                    mass=".035",
                    material="steel",
                    solref=".004 1",
                )
                _geom(
                    n,
                    "box",
                    (0, a * 0.015, 0),
                    (0.011, 0.004, 0.010),
                    mass=".025",
                    material="steel",
                    solref=".004 1",
                )
            tool = world.find(f".//body[@name='{name}']")
            k = name + f"_bit{j}"
            _visual(tool, "box", (0, s * 0.14, -0.105), (0.017, 0.14, 0.012), material="steel")
            _visual(tool, "box", (0, s * 0.14, -0.091), (0.018, 0.14, 0.003), material="hazard")
            bit = ET.SubElement(tool, "body", name=k, pos=f"0 {s * 0.18} -.201")
            for label, axis, rng, kp, kv, force in [
                ("slide", f"0 {s} 0", "-.08 .165", 3500, 42, 25),
                ("feed", "0 0 -1", "0 .17", 2000, 32, 32),
            ]:
                joint = k + "_" + label
                ET.SubElement(
                    bit, "joint", name=joint, type="slide", axis=axis, range=rng, armature=".08"
                )
                ET.SubElement(
                    root.find("actuator"),
                    "position",
                    name=joint,
                    joint=joint,
                    kp=str(kp),
                    kv=str(kv),
                    forcerange=f"-{force} {force}",
                )
            ET.SubElement(
                bit,
                "joint",
                name=k + "_spin",
                type="hinge",
                axis="0 0 -1",
                armature=".0003",
                damping=".0005",
            )
            ET.SubElement(
                root.find("actuator"),
                "velocity",
                name=k + "_rpm",
                joint=k + "_spin",
                kv=".03",
                forcerange="-.18 .18",
            )
            _geom(
                bit,
                "cylinder",
                (0, 0, -0.022),
                (0.014, 0.022),
                mass=".095",
                friction="1 .018 .001",
                condim="4",
                priority="3",
                solref=".004 1",
                rgba=".72 .11 .035 1",
            )
            _visual(bit, "box", (0.012, 0, -0.021), (0.003, 0.002, 0.018), material="hazard")
            _visual(bit, "cylinder", (0, 0, 0.127), (0.008, 0.127), material="steel")


def react(r):
    """Compliant screw pair, 6 mm of axial travel per relative revolution."""
    d = r.data
    for t, info in r.fasteners.items():
        B = d.body("bolt" + t)
        N = d.body("nut" + t)
        a = math.atan2(B.xmat[3], B.xmat[0]) - math.atan2(N.xmat[3], N.xmat[0])
        rel = B.xpos - N.xpos
        if info[0] is None:
            if rel[2] > 0.072:
                continue
            if np.linalg.norm(rel[:2]) > 0.0023:
                raise DualBodyError(f"Off centre {t}: {rel}")
            info[0] = a
        info[1] -= math.remainder(a - info[0], math.tau)
        info[0] = a
        z = 0.072 - info[1] * 0.006 / math.tau
        delta = rel.copy()
        delta[2] -= z
        speed = d.joint("bolt" + t).qvel - d.joint("nut" + t).qvel
        force = delta * 11000 + speed[:3] * 24
        if np.linalg.norm(force) > 120:
            raise DualBodyError(f"Overload {t} {force}")
        d.xfrc_applied[B.id, :3] = -force
        d.xfrc_applied[N.id, :3] = force
        torque = force[2] * 0.006 / math.tau - 0.001 * speed[5] - 0.010 * math.tanh(speed[5] * 0.45)
        if info[1] > 28 and abs(speed[5]) < 0.5:
            torque = -0.003 * speed[5]
        d.xfrc_applied[B.id, 5] = torque
        d.xfrc_applied[N.id, 5] = -torque


def verify(r):
    if len(r.fasteners) != 4 or not all(r._touching("beam", f"frame_{e}") for e in range(2)):
        raise DualBodyError("Incomplete eave connection")
    for t, (_, angle) in r.fasteners.items():
        if (
            angle < 4.75 * math.tau
            or not r._touching("bolt" + t, "beam")
            or not r._touching("nut" + t, "base" + t)
        ):
            raise DualBodyError(f"Unseated hardware {t} at {angle / math.tau:.3f} turns")


def fasten(r, seat, allowed, *, motor=True):
    m, d = r.model, r.data
    tasks = []
    pushed = set()
    driven = set()
    for e, name in enumerate(ENDS):
        for j in (0, 1):
            bit = name + f"_bit{j}"
            tag = str(e) + str(int(r.pose(bit)[0][0] > X))
            tasks.append((bit, tag))
            for ob in ("tray", "bolt"):
                allowed = allowed | {frozenset([m.body(bit).id, m.body(ob + tag).id])}

    def move(out, feed, time):
        a = d.actuator(tasks[0][0] + "_slide").ctrl[0]
        p = d.actuator(tasks[0][0] + "_feed").ctrl[0]
        for i, u in enumerate(np.linspace(0, 1, round(time / m.opt.timestep))):
            f = u * u * (3 - 2 * u)
            for b, t in tasks:
                d.actuator(b + "_slide").ctrl[0] = a + (out - a) * f
                d.actuator(b + "_feed").ctrl[0] = p + (feed - p) * f
            r._step(allowed)
            if i % 10 == 0:
                for b, t in tasks:
                    if r._touching(b, "tray" + t):
                        pushed.add(t)
        r.hold(0.2, allowed)

    if (
        seat != 0
        or not all(r._touching("beam", f"frame_{e}") for e in range(2))
        or any(abs(d.joint("travel" + t).qpos[0]) > 0.002 for b, t in tasks)
    ):
        raise DualBodyError("Check beam seats and tray origins")
    r.stage = "Slide hardware trays"
    move(0.09, 0, 0.85)
    move(0.09, 0.097, 0.5)
    r.fasteners = {t: [None, 0.0] for b, t in tasks}
    move(-0.036, 0.097, 2.3)
    move(-0.013, 0.097, 0.4)
    move(-0.013, 0, 0.55)
    move(0, 0, 0.35)
    for b, t in tasks:
        corr = abs(r.pose("tray" + t)[0][0] - X) - abs(r.pose(b)[0][0] - X)
        d.actuator(b + "_slide").ctrl[0] = corr
    r.hold(0.2, allowed)
    r.stage = "Drive eave bolts"
    for k in range(3200):
        for b, t in tasks:
            d.actuator(b + "_feed").ctrl[0] = min(0.154, k * 0.00019)
            d.actuator(b + "_rpm").ctrl[0] = (
                16 if motor and k > 390 and r.fasteners[t][1] < 30.85 else 0
            )
        r._step(allowed)
        if k % 10 == 0:
            for b, t in tasks:
                if d.actuator(b + "_rpm").ctrl[0] and r._touching(b, "bolt" + t):
                    driven.add(t)
    for b, t in tasks:
        d.actuator(b + "_rpm").ctrl[0] = 0
        d.actuator(b + "_feed").ctrl[0] = 0
    r.hold(0.9, allowed)
    verify(r)
    for b, t in tasks:
        travel = float(d.joint("travel" + t).qpos[0])
        if travel < 0.1 or t not in pushed or t not in driven:
            raise DualBodyError("Missing driver contact " + t)
        r._receipt(
            "fasten",
            "bolt" + t,
            b.split("_clamp")[0],
            nut="nut" + t,
            travel_mm=round(travel * 1000, 2),
            turns=round(r.fasteners[t][1] / math.tau, 3),
        )
    move(0, 0, 0.45)
    r.stage = "Release after fastening"
