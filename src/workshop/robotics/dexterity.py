"""Wrist manipulation on the existing roof lift."""

import xml.etree.ElementTree as ET

import numpy as np

from .dual_body import CENTRELINE_X_M, SEATS_M
from .dual_body_control import DualBodyError
from .mjcf_parts import _geom, _joint

X = CENTRELINE_X_M - SEATS_M[0][0]
Z = SEATS_M[0][1]
ARMS = ("a_left", "b_right")


def equip(root, world):
    beam = world.find("body[@name='beam']")
    for i, arm in enumerate(ARMS):
        s = 1 - 2 * i
        y = 2.25 * s
        tool = world.find(f".//body[@name='{arm}_clamp']")
        _geom(tool, "box", (0, 0.142, -0.113), (0.016, 0.142, 0.011), mass=".1", material="steel")
        _geom(tool, "box", (0, 0.27, -0.237), (0.012, 0.012, 0.114), mass=".09", material="steel")
        _geom(tool, "box", (0, 0.27, -0.355), (0.055, 0.018, 0.012), mass=".05", material="hazard")
        for p, k in [(1, "p"), (-1, "n")]:
            name = arm + "_finger_" + k
            finger = ET.SubElement(tool, "body", name=name, pos=f"{p * 0.042} {0.27} -.43")
            _joint(root, finger, name, "slide", f"{-p} 0 0", (0, 0.024), 4200, 42, 32, 0.06)
            _geom(finger, "box", (0, 0, 0.034), (0.004, 0.006, 0.034), mass=".04", material="steel")
            pad = ET.SubElement(finger, "body", name=name + "_pad", pos=f"{-p * 0.006} 0 0")
            _joint(root, pad, name + "_roll", "hinge", "1 0 0", (-2.5, 2.5), 3, 0.08, 0.45, 0.0009)
            _geom(
                pad,
                "cylinder",
                (0, 0, 0),
                (0.008, 0.003),
                euler="0 1.5707963 0",
                mass=".02",
                rgba=".9 .21 .07 1",
                priority="2",
                condim="4",
                friction="1.2 .006 .0001",
                solref=".004 1",
                solimp=".99 .999 .001",
            )
        seat = ET.SubElement(world, "body", name="seat" + str(i), pos=f"{X - 0.19} {y} {Z}")
        for parent, ox, oy, z in [(beam, -0.19, y, -0.094), (seat, 0, 0, -0.006)]:
            for a in [-1, 1]:
                _geom(
                    parent,
                    "box",
                    (ox + a * 0.0325, oy, z),
                    (0.0175, 0.042, 0.006),
                    material="primer",
                    mass=".09",
                )
                _geom(
                    parent,
                    "box",
                    (ox, oy + a * 0.0285, z),
                    (0.015, 0.0135, 0.006),
                    material="primer",
                    mass=".045",
                )
            _geom(
                parent,
                "box",
                (ox + 0.095, oy, z),
                (0.045, 0.042, 0.006),
                material="steel",
                mass=".12",
            )
        box = ET.SubElement(world, "body", name="bin" + str(i), pos=f"{X - 0.44} {y} {Z + 0.02}")
        _geom(box, "box", (0, 0, -0.006), (0.132, 0.19, 0.006), material="frame_mat")
        for a in [-1, 1]:
            _geom(box, "box", (a * 0.135, 0, 0.022), (0.003, 0.19, 0.022), material="hazard")
            _geom(box, "box", (0, a * 0.193, 0.022), (0.135, 0.003, 0.022), material="hazard")
        _geom(box, "box", (0.178, 0.127, -0.04), (0.18, 0.026, 0.012), material="steel")
        _geom(box, "box", (0, 0.127, -0.025), (0.02, 0.026, 0.014), material="steel")
        bolt = ET.SubElement(
            world,
            "body",
            name="bolt" + str(i),
            pos=f"{X - 0.46} {y} {Z + 0.041}",
            euler="0 -1.5707963 0",
        )
        ET.SubElement(bolt, "freejoint", name="bolt" + str(i))
        _geom(
            bolt,
            "box",
            (0, 0, 0),
            (0.019, 0.019, 0.01),
            mass=".09",
            rgba=".95 .42 .07 1",
            solref=".004 1",
        )
        _geom(
            bolt,
            "cylinder",
            (0, 0, -0.035),
            (0.009, 0.025),
            mass=".099",
            material="steel",
            solref=".004 1",
        )
        nut = ET.SubElement(
            world, "body", name="nut" + str(i), pos=f"{X - 0.46} {y + s * 0.107} {Z + 0.031}"
        )
        ET.SubElement(nut, "freejoint", name="nut" + str(i))
        for a in (-1, 1):
            _geom(
                nut,
                "box",
                (a * 0.015, 0, 0),
                (0.004, 0.019, 0.01),
                mass=".035",
                material="steel",
                solref=".004 1",
            )
            _geom(
                nut,
                "box",
                (0, a * 0.015, 0),
                (0.011, 0.004, 0.01),
                mass=".025",
                material="steel",
                solref=".004 1",
            )


def register(r, allowed):
    from .dual_body_control import Move

    r.stage = "Register the bolt holes"
    for _ in range(2):
        pos, rot = r.pose("beam")
        a = np.arctan2(rot[1, 0], rot[0, 0])
        delta = np.array([[np.cos(a), np.sin(a), 0], [-np.sin(a), np.cos(a), 0], [0, 0, 1]])
        moves = []
        r._sync()
        for arm in r.arms.values():
            p, R = r.flange(arm)
            target = delta @ (p - pos) + np.array([X, 0, pos[2]])
            q = r.data.qpos[arm.qpos].copy()
            end = r._ik(arm, target, delta @ R, q)
            if end is None:
                raise DualBodyError("Registration IK")
            moves.append(Move(arm, np.linspace(q, end, 10), 0.08, allowed))
        r.run(moves)
        if not r._beam_held():
            raise DualBodyError("Lost beam at registration")


def install(r, allowed):
    from .dual_body_control import Move

    d = r.data
    names = ["bolt0", "bolt1"]
    tools = [r.arms[a] for a in ARMS]

    def pads(i):
        return [ARMS[i] + "_finger_" + k + "_pad" for k in "pn"]

    def pos(i):
        return np.mean([r.pose(p)[0] for p in pads(i)], axis=0)

    def bolt(i):
        return r.pose(names[i])[0]

    def grasp(i):
        return all(r._touching(name, names[i]) for name in pads(i))

    for i, a in enumerate(tools):
        for p in pads(i):
            allowed = allowed | {frozenset([r.model.body(p).id, r.model.body(names[i]).id])}
        for k in "pn":
            d.actuator(a.attached + "_jaw_" + k + "_servo").ctrl[0] = 0
    r.hold(0.55, allowed)

    def move(targets, speed=0.42, active=(0, 1)):
        group = []
        r.held_parts = {
            a.id: (names[i], *r._relative(a, names[i])) for i, a in enumerate(tools) if grasp(i)
        }
        r._sync()
        for i, a in enumerate(tools):
            if i not in active:
                continue
            r._sync()
            p, R = r.flange(a)
            goal = p + targets[i] - pos(i)
            q = r._line(a, d.qpos[a.qpos].copy(), [p, goal], R, allowed)
            if q is None:
                raise DualBodyError(f"Path {i} {pos(i)} to {targets[i]}")
            group.append(Move(a, q, speed, allowed))
        r.run(group)

    def pinch(ctrl, active=(0, 1)):
        for i in active:
            a = ARMS[i]
            for k in "pn":
                d.actuator(a + "_finger_" + k + "_servo").ctrl[0] = ctrl
        r.hold(0.25, allowed)

    def up(z):
        return [pos(i) + [0, 0, z] for i in range(2)]

    r.stage = "Reach for loose bolts"
    move(up(0.185))
    move([bolt(i) + [0, 0, 0.10] for i in range(2)])
    pending = [0, 1]
    for attempt in range(1, 4):
        r.stage = "Reach for loose bolts" if attempt == 1 else "Reacquire loose bolt"
        move([bolt(i) for i in range(2)], 0.22, pending)
        r.stage = f"Pinch attempt {attempt}"
        pinch(0.019, pending)
        r.stage = "Lift bolts"
        move(up(0.16), 0.3, pending)
        failed = []
        for i in pending:
            rise = bolt(i)[2] - r.pose("bin" + str(i))[0][2]
            if grasp(i) and rise > 0.12:
                r._receipt(
                    "lift_bolt",
                    names[i],
                    ARMS[i],
                    attempt=attempt,
                    above_floor_mm=round(float(rise) * 1000, 2),
                )
            else:
                failed.append(i)
                r.receipts.append(
                    dict(
                        time=round(float(d.time), 3),
                        action="missed_grip",
                        subject=names[i],
                        arm=ARMS[i],
                        verified=False,
                        evidence=dict(attempt=attempt),
                    )
                )
        if not failed:
            break
        pending = failed
        r.stage = "Open and recheck the bin"
        pinch(0, pending)
        for i in pending:
            if not r._touching(names[i], "bin" + str(i)):
                raise DualBodyError("Recovery needs a new pickup location")
        move([bolt(i) + [0, 0, 0.10] for i in range(2)], 0.25, pending)
    else:
        raise DualBodyError("Pickup retries exhausted")
    r.stage = "Roll bolts"
    angles = [np.arccos(np.clip(r.pose(name)[1][2, 2], -1, 1)) for name in names]
    for n in range(501):
        for i, a in enumerate(ARMS):
            for k in "pn":
                d.actuator(a + "_finger_" + k + "_roll_servo").ctrl[0] = angles[i] * n / 500
        r._step(allowed)
    r.hold(0.2, allowed)

    def target(i, height):
        return r.pose("seat" + str(i))[0] + [0, 0, height] + pos(i) - bolt(i)

    r.stage = "Carry bolts to holes"
    if not all(grasp(i) for i in range(2)):
        raise DualBodyError("Lost grip during roll")
    move([target(i, 0.13) for i in range(2)])
    r.stage = "Insert through end plates"
    for attempt in range(3):
        move([target(i, 0.052) for i in range(2)], 0.15)
        if not all(grasp(i) for i in range(2)):
            raise DualBodyError("Lost grip during insertion")
        if all((bolt(i) - 0.06 * r.pose(names[i])[1][:, 2])[2] < Z - 0.003 for i in range(2)):
            break
        r.stage = "Withdraw and realign bolts"
        move(up(0.04), 0.18)
    else:
        raise DualBodyError("Insertion retries exhausted")
    pinch(0)
    r.held_parts.clear()
    move(up(0.15))
    verify_bolts(r)
    for i in range(2):
        r._receipt("insert_bolt", names[i], ARMS[i], attempt=attempt + 1)
    r.stage = "Clear the plate"
    for a in ARMS:
        for k in "pn":
            d.actuator(a + "_finger_" + k + "_roll_servo").ctrl[0] = 0
    r.hold(0.4, allowed)


def verify_bolts(r):
    for i in range(2):
        name = "bolt" + str(i)
        p, R = r.pose(name)
        tip = p - 0.06 * R[:, 2]
        seat = r.pose("seat" + str(i))[0]
        if (
            not r._touching(name, "beam")
            or not r._touching("beam", f"frame_{i}")
            or tip[2] >= Z - 0.012
            or np.linalg.norm((tip - seat)[:2]) > 0.006
            or abs(p[2] - Z - 0.022) > 0.001
        ):
            raise DualBodyError("Bolt is not seated " + name)
