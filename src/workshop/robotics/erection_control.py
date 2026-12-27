"""Drive the stand-in crane through the first-bay erection sequence.

The crane lifts by clamp contact and friction alone. A bolted joint is a set of point
constraints switched on only after the live hole positions pass the clearance gate, and the
points are captured where the steel actually sits. No live pose is ever written.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from .erection import (
    ACTUATORS,
    APEX_GAP,
    BAR_DROP,
    BAY,
    BOOM_MIN,
    HALF_SPAN,
    HEAD,
    IN,
    MAST,
    OUTRIGGERS,
    PEDESTAL,
    PITCH,
    PIVOT_Z,
    ROD_RADIUS,
    ROD_SLACK,
    ROD_YIELD,
    SECTION_STROKE,
    build_erection,
    build_rods,
    top,
)

JAWS = ("ip", "in", "op", "on")
FULL_SPREAD = 1.6
SPEED, SLEW_SPEED, TILT_SPEED = 0.75, 0.16, 0.20
CHASSIS_MASS, CHASSIS_CG_Y = 19000.0, 14.2
ROD_TENSION = 5000.0  # N; taut, about a tenth of what the threads can take
ROD_DAMPING = 2000.0  # N s/m
ROD_PULL_LIMIT = 0.001  # m; tightening a pair must not move any steel this far
SQUARE = 0.0032  # m; most the two diagonals of an X may differ from their drawn difference
ROD_CLEAR = 0.010  # m of air wanted around every rod


class ErectionError(RuntimeError):
    pass


def rot(yaw, tilt):
    cy, sy, ct, st = math.cos(yaw), math.sin(yaw), math.cos(tilt), math.sin(tilt)
    return np.array([[cy * ct, -sy, cy * st], [sy * ct, cy, sy * st], [-st, 0, ct]])


class Erector:
    def __init__(self, seed=0, record_hz=30, scene=None):
        """`scene` is (model, data) when the site is shared with another machine."""
        self.xml, self.parts, joints = build_erection()
        self.steel = tuple(self.parts)  # the building itself, whatever else the crane may lift
        self.joints = {j.name: j for j in joints}
        if scene is None:
            model = mujoco.MjModel.from_xml_string(self.xml)
            scene = model, mujoco.MjData(model)
        self.model, self.data = scene
        self.seed = seed
        m, d = self.model, self.data
        self.qadr = {j: m.joint(j).qposadr[0] for j in ACTUATORS}
        self.act = {j: m.actuator(j).id for j in ACTUATORS}
        self.jaw = {t: (m.actuator(f"jaw_{t}").id, m.actuator(f"draw_{t}").id) for t in JAWS}
        self.body = {n: m.body(n).id for n in self.parts}
        self.owner = {
            i: m.body(m.geom_bodyid[i]).name if m.geom_bodyid[i] else "site" for i in range(m.ngeom)
        }
        self.pads = {i for i in range(m.ngeom) if m.geom(i).name.startswith(("pad_", "guide_"))}
        self.crane = {
            i for i in range(m.ngeom) if m.geom_contype[i] & 2 and not m.geom_conaffinity[i]
        }
        turret = m.body("turret").id
        self.crane_bodies = [i for i in range(1, m.nbody) if m.body_rootid[i] == turret]
        self.eq = {
            j.name: [m.equality(f"{j.name}_{k}").id for k in range(len(j.points))] for j in joints
        }
        self.rods = {r.name: r for r in build_rods()}
        self.tendon = {n: m.tendon(n).id for n in self.rods}
        self._scatter()
        self.command = {j: 0.0 for j in ACTUATORS}
        self.integral = dict.fromkeys(ACTUATORS, 0.0)
        self.velocity = dict.fromkeys(ACTUATORS, 0.0)
        self.held: list[str] = []
        self.let_go = [], np.zeros(3)  # parts last released, and where the tool was
        self.allowed: set[str] = set()
        self.steps = 0
        self.record_every = round(1 / (record_hz * m.opt.timestep)) if record_hz else 0
        self.frames, self.events = [], []
        self.sway = {}  # what each sway test looked like, for the film
        self.receipts = []
        self.min_margin = math.inf
        self.peak_moment = 0.0
        # tool state: pivot position, yaw, tilt, spread, head tilt, roll about the clamp axis
        self.state = np.array([0.0, 5.0, 5.0, 0.0, 0.0, 0.6, 0.0, 0.0])
        q, _ = self._ik(self.state)
        for j, v in q.items():
            d.qpos[self.qadr[j]] = v
        self._set(q)
        for t in JAWS:
            d.qpos[m.joint(f"jaw_{t}").qposadr[0]] = 0.22
            d.ctrl[self.jaw[t][0]] = 0.22
            d.ctrl[self.jaw[t][1]] = 0.0
        self.last = dict(q)
        mujoco.mj_forward(m, d)

    def _scatter(self):
        """Delivery error of a few millimetres and milliradians, before time starts."""
        rng = np.random.default_rng(self.seed)
        for name in self.parts:
            a = self.model.joint(f"free_{name}").qposadr[0]
            self.data.qpos[a : a + 2] += rng.uniform(-0.008, 0.008, 2)
            half = rng.uniform(-0.002, 0.002) / 2
            out = np.zeros(4)
            turn = np.array([math.cos(half), 0, 0, math.sin(half)])
            mujoco.mju_mulQuat(out, turn, self.data.qpos[a + 3 : a + 7].copy())
            self.data.qpos[a + 3 : a + 7] = out
            self.data.qpos[a + 2] += 0.001

    # Kinematics ---------------------------------------------------------------------------

    def _ik(self, state):
        x, y, z, yaw, tilt, spread, bend, roll = state
        dx, dy = x - PEDESTAL[0], y - PEDESTAL[1]
        angle = math.atan2(dy, dx)
        slew = math.remainder(angle + math.pi / 2, 2 * math.pi)
        r, h = math.hypot(dx, dy), z + MAST - PIVOT_Z
        luff, length = math.atan2(h, r), math.hypot(r, h)
        extend = (length - BOOM_MIN) / 2
        if not -1e-6 <= extend <= SECTION_STROKE:
            raise ErectionError(f"boom length {length:.2f} m is out of range")
        hinge = spread + HEAD * math.sin(bend)
        return {
            "slew": slew,
            "luff": luff,
            "extend1": extend,
            "extend2": extend,
            "tip_level": -luff,
            "yaw": yaw - (slew - math.pi / 2),
            "tilt": tilt,
            "roll": roll,
            "carriage_i": hinge,
            "carriage_o": hinge,
            "head_i": bend,
            "head_o": -bend,
        }, length

    def _set(self, q):
        dt = self.model.opt.timestep
        for j, target in q.items():
            speed = (target - getattr(self, "last", q)[j]) / dt
            kp, kv, _ = ACTUATORS[j]
            error = target - self.data.qpos[self.qadr[j]]
            self.integral[j] = float(np.clip(self.integral[j] + 4.0 * error * dt, -0.05, 0.05))
            self.data.ctrl[self.act[j]] = target + self.integral[j] + kv / kp * speed
        self.last = dict(q)

    def grip_state(self, part, position=None, dyaw=0.0, dtilt=0.0):
        """Tool state that puts the shoes on `part` standing at the given pose."""
        p = self.parts[part]
        if position is None:
            position, matrix = self.pose(part)
            # Small measured yaw/tilt away from the design axes.
            nominal = rot(dyaw, dtilt)
            delta = matrix @ nominal.T
            dyaw += math.atan2(delta[1, 0] - delta[0, 1], 2)
            dtilt += math.atan2(delta[0, 2] - delta[2, 0], 2)
        base = np.asarray(position) + rot(dyaw, dtilt) @ p.grip
        yaw, tilt = p.yaw + dyaw, p.tilt + dtilt
        pivot = base + rot(yaw, tilt) @ np.array([0, 0, BAR_DROP + HEAD])
        return np.array([*pivot, yaw, tilt, p.spread, 0.0, 0.0])

    def rafter_state(self, centre, yaw=0.0, tilt=0.0):
        """Tool state for a joined rafter whose design origin (mid-span, z=0) is `centre`."""
        surface = top(240) * IN - FULL_SPREAD * math.tan(PITCH)
        drop = np.array([0, 0, surface + HEAD * math.cos(PITCH) + BAR_DROP])
        pivot = np.asarray(centre) + rot(yaw, tilt) @ drop
        return np.array([*pivot, yaw, tilt, FULL_SPREAD, PITCH, 0.0])

    # Stepping -----------------------------------------------------------------------------

    def step(self, state):
        q, _ = self._ik(state)
        self._set(q)
        self._advance()
        self.state = np.array(state, float)
        self.steps += 1
        if self.steps % 5 == 0:
            self._watch()
        if self.steps % 50 == 0:
            self._stability()
        if self.record_every and self.steps % self.record_every == 0:
            self.frames.append(np.r_[self.data.time, self.data.qpos].astype(np.float32))

    def _advance(self):
        """One physics step; a scene shared with another machine overrides this."""
        mujoco.mj_step(self.model, self.data)

    def hold(self, seconds):
        for _ in range(round(seconds / self.model.opt.timestep)):
            self.step(self.state)

    def move(self, goal, speed=SPEED, slew=SLEW_SPEED):
        """Quintic move, interpolated in crane polar coordinates."""
        start, goal = self.state.copy(), np.asarray(goal, float)

        def polar(s):
            dx, dy = s[0] - PEDESTAL[0], s[1] - PEDESTAL[1]
            a = math.remainder(math.atan2(dy, dx) + math.pi / 2, 2 * math.pi)
            return math.hypot(dx, dy), a

        (r0, a0), (r1, a1) = polar(start), polar(goal)
        linear = np.linalg.norm(goal[:3] - start[:3]) < 1.2
        peak = 1.875
        duration = max(
            0.15,
            peak * abs(r1 - r0) / speed,
            peak * abs(goal[2] - start[2]) / speed,
            peak * np.linalg.norm(goal[:3] - start[:3]) / speed if linear else 0,
            peak * abs(a1 - a0) / slew,
            peak * np.abs(goal[3:5] - start[3:5]).max() / TILT_SPEED,
            peak * np.abs(goal[5:] - start[5:]).max() / 0.4,
        )
        n = math.ceil(duration / self.model.opt.timestep)
        for i in range(1, n + 1):
            t = i / n
            s = t**3 * (10 - 15 * t + 6 * t * t)
            state = start + s * (goal - start)
            if not linear:
                r, a = r0 + s * (r1 - r0), a0 + s * (a1 - a0) - math.pi / 2
                state[:2] = PEDESTAL + r * np.array([math.cos(a), math.sin(a)])
            self.step(state)

    def _leaving(self, name):
        """The tool still rests on a part it has let go of until it has lifted 20 mm off it."""
        parts, at = self.let_go
        return name in parts and np.linalg.norm(self.state[:3] - at) < 0.02

    def _watch(self):
        d = self.data
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > -1e-4:
                continue
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in self.crane:
                    other = self.owner[b]
                    if a in self.pads and (other in self.held or self._leaving(other)):
                        continue
                    self._fail(f"crane {self.owner[a]} touched {other}")
                elif self.owner[a] in self.held:
                    other = self.owner[b]
                    if b in self.crane or other in self.held or other in self.allowed:
                        continue
                    self._fail(f"{self.owner[a]} touched {other}")

    def _fail(self, message):
        where = {n: np.round(self.pose(n)[0], 3).tolist() for n in self.held}
        raise ErectionError(f"t={self.data.time:.1f} s: {message}; held {where}")

    def _stability(self):
        """Quasi-static tipping check from live masses and positions."""
        d, m = self.data, self.model
        mass, moment = CHASSIS_MASS, CHASSIS_MASS * np.array([0.0, CHASSIS_CG_Y])
        load = 0.0
        for i in self.crane_bodies + [self.body[n] for n in self.held]:
            mass += m.body_mass[i]
            moment = moment + m.body_mass[i] * d.xipos[i][:2]
            if i in [self.body[n] for n in self.held]:
                load += m.body_mass[i] * np.linalg.norm(d.xipos[i][:2] - PEDESTAL)
        cg = moment / mass
        corners = np.array(OUTRIGGERS)
        margins = []
        for a, b in zip(corners, np.roll(corners, -1, axis=0)):
            e = (b - a) / np.linalg.norm(b - a)
            margins.append(e[0] * (cg - a)[1] - e[1] * (cg - a)[0])
        self.min_margin = min(self.min_margin, min(margins))
        self.peak_moment = max(self.peak_moment, load * 9.81 / 1000)
        if min(margins) <= 0:
            self._fail("crane would tip")

    # Measuring ----------------------------------------------------------------------------

    def pose(self, part):
        b = self.body[part]
        return self.data.xpos[b].copy(), self.data.xmat[b].reshape(3, 3).copy()

    def points(self, part, points):
        p, r = self.pose(part)
        return p + np.asarray(points) @ r.T

    def misfit(self, joint):
        """Worst in-plane bolt-hole offset and signed gap, in metres."""
        j = self.joints[joint]
        mine = self.points(j.part, j.points)
        other = (
            self.points(j.other, j.other_points) if j.other else np.asarray(j.other_points, float)
        )
        delta, n = mine - other, np.array(j.normal, float)
        gap = delta @ n
        plane = np.linalg.norm(delta - np.outer(gap, n), axis=1)
        return float(plane.max()), float(np.abs(gap).max()), delta.mean(axis=0)

    # Work ---------------------------------------------------------------------------------

    def event(self, text, **extra):
        self.events.append({"time": round(float(self.data.time), 3), "text": text, **extra})

    def _jaws(self, width=None, force=None):
        for t in JAWS:
            lateral, draw = self.jaw[t]
            if width is not None:
                self.data.ctrl[lateral] = width
            if force is not None:
                limit = max(force, 3000)
                self.model.actuator_forcerange[draw] = (-limit, limit)
                self.data.ctrl[draw] = 0.075 if force else 0.0

    def clamp(self, parts, approach):
        """Lower onto the steel, close the hooks under the flange, and draw them tight."""
        width = self.parts[parts[0]].width / 2
        force = self.parts[parts[0]].clamp
        self._jaws(width + 0.055)
        normal = rot(approach[3], approach[4])[:, 2]
        above, touch = approach.copy(), approach.copy()
        above[:3] += normal * 0.35
        # Clear whatever was just set, swing at height, then come down.
        clear = self.state.copy()
        clear[2] = max(clear[2] + 0.2, 4.6)
        self.move(clear)
        across = above.copy()
        across[2] = clear[2]
        self.move(across)
        self.move(above)
        self.move(touch, speed=0.25)
        self.held = list(parts)
        self.allowed |= {"site"}
        # Side guides centre the flange before the hooks pull up.
        self._jaws(width + 0.02)
        self.hold(0.3)
        self._jaws(width - 0.0002)
        self.hold(0.7)
        self._jaws(force=force)
        self.hold(0.8)
        self.check_grip()
        self.reference = self._relative()

    def _relative(self):
        b = self.model.body("spreader").id
        r = self.data.xmat[b].reshape(3, 3)
        return [r.T @ (self.pose(n)[0] - self.data.xpos[b]) for n in self.held]

    def check_grip(self):
        """Every hook and both shoes must bear on the held steel."""
        touching = set()
        force = np.zeros(6)
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in self.pads and self.owner[b] in self.held:
                    mujoco.mj_contactForce(self.model, self.data, i, force)
                    if force[0] > 50 and self.model.geom(a).name.startswith("pad_"):
                        touching.add(self.model.geom(a).name)
        if len(touching) != 6:
            self._fail(f"grip has {len(touching)} of 6 pads bearing: {sorted(touching)}")

    def release(self, back=0.35):
        slip = max(np.linalg.norm(a - b) for a, b in zip(self._relative(), self.reference))
        width = self.parts[self.held[0]].width / 2
        self._jaws(force=0.0)
        self.hold(0.5)
        self._jaws(width + 0.055)
        self.hold(0.7)
        self.let_go = self.held, self.state[:3].copy()
        self.held, self.allowed = [], set()
        away = self.state.copy()
        away[:3] += rot(away[3], away[4])[:, 2] * back
        self.move(away)
        return slip

    def survey(self, error, seconds=2.5, limit=0.03):
        """Trim the tool against a measured position (and yaw) error, as a surveyor would."""
        state = self.state.copy()
        n = round(seconds / 0.1)
        for _ in range(n):
            e = np.asarray(error(), float)
            step = 0.35 * e
            step = np.clip(step, -0.002, 0.002)
            state[: len(step)] -= step
            if np.abs(state[: len(step)] - self.state[: len(step)]).max() > limit:
                self._fail("survey correction is implausibly large")
            begin = self.state.copy()
            for i in range(50):
                self.step(begin + (state - begin) * (i + 1) / 50)

    def bolt(self, joint, only=None):
        """Accept the live fit, then join the parts exactly where they sit.

        `only` fastens one bolt of the pattern. The joint counts as bolted once all are in.
        """
        j = self.joints[joint]
        plane, gap, _ = self.misfit(joint)
        if plane > j.tolerance or gap > 0.004:
            self._fail(
                f"{joint}: holes off by {plane * 1000:.2f} mm, gap {gap * 1000:.2f} mm "
                f"(limit {j.tolerance * 1000:.1f} and 4.0)"
            )
        mine = self.points(j.part, j.points)
        for k, eq in enumerate(self.eq[joint]):
            if only is not None and k != only:
                continue
            self.model.eq_data[eq, :3] = j.points[k]
            if j.other:
                p, r = self.pose(j.other)
                self.model.eq_data[eq, 3:6] = r.T @ (mine[k] - p)
            else:
                self.model.eq_data[eq, 3:6] = mine[k]
            self.data.eq_active[eq] = 1
        if not all(self.data.eq_active[eq] for eq in self.eq[joint]):
            return
        self.event(f"bolted {joint}", bolted=joint)
        self.receipts.append(
            {
                "joint": joint,
                "hole_offset_mm": round(plane * 1000, 3),
                "gap_mm": round(gap * 1000, 3),
                "limit_mm": j.tolerance * 1000,
                "time": round(float(self.data.time), 2),
            }
        )

    def _pose_error(self, part, goal, yaw=0.0):
        def error():
            p, r = self.pose(part)
            grip = self.parts[part].grip
            now, want = p + r @ grip, np.asarray(goal) + rot(yaw, 0) @ grip
            turn = math.atan2((r @ rot(yaw, 0).T)[1, 0], 1)
            tilt = math.asin(np.clip((r @ rot(yaw, 0).T)[0, 2], -1, 1))
            return [*(now - want), turn, tilt]

        return error

    def _column_error(self, name, goal):
        base = self._pose_error(name, goal)

        def error():
            lean = math.asin(np.clip(self.pose(name)[1][2, 1], -1, 1))
            return [*base(), 0.0, 0.0, lean * math.sin(self.state[4])]

        return error

    def raise_to(self, z):
        up = self.state.copy()
        up[2] = max(z, up[2])
        self.move(up)
        self.allowed.discard("site")

    def lift_and_check(self):
        up = self.state.copy()
        up[2] += 0.12
        self.move(up, speed=0.2)
        self.check_grip()

    def column(self, name):
        p = self.parts[name]
        self.event(f"Stand {label(name)}")
        _, _, dtilt = p.store
        self.clamp([name], self.grip_state(name, dtilt=dtilt))
        self.lift_and_check()
        self.raise_to(4.6)
        over = self.grip_state(name, p.goal + [0, 0, 1.8])
        # Stand it up well clear of the racks and the assembly stands.
        mid = over.copy()
        mid[1] = max(p.goal[1] + 1.2, 4.0) if p.goal[1] < 4 else 5.6
        self.move(mid)
        self.move(over)
        near = self.grip_state(name, p.goal + [0, 0, 0.17])
        self.move(near)
        self.survey(self._column_error(name, p.goal + [0, 0, 0.17]))
        down = self.state.copy()
        down[2] -= 0.1705
        self.allowed.add("site")
        self.move(down, speed=0.12)
        self.survey(self._column_error(name, p.goal + [0, 0, 0.0005]), seconds=1.5)
        self.hold(0.3)
        self.bolt(f"{name}_base")
        self.hold(0.8)
        slip = self.release(0.5)
        # Swing the clamp level inside the bay before travelling.
        level = self.state.copy()
        level[:3] = [level[0] * 0.6, level[1] + 0.5, 4.6]
        level[4] = level[7] = 0.0
        self.move(level)
        self._placed(name, slip)

    def half_rafter(self, name, first):
        p = self.parts[name]
        self.event(f"Set {label(name)} on the assembly stands")
        self.clamp([name], self.grip_state(name))
        self.lift_and_check()
        self.raise_to(4.6)
        side = 1 if name.endswith("l") else -1
        out = 0.0 if first else 0.06
        goal = p.goal.copy()
        high = goal + [-side * (out + 0.25), 0, 0.9]
        self.move(self.grip_state(name, high))
        near = goal + [-side * out, 0, 0.10]
        self.move(self.grip_state(name, near), speed=0.4)
        self.survey(self._pose_error(name, near))
        if first:
            down = self.state.copy()
            down[2] -= 0.098
            self.allowed.add("site")
            self.move(down, speed=0.15)
            self.hold(0.4)
        else:
            mate = name[:-1] + "l"
            self.allowed |= {"site", mate}
            joint = f"apex_{name[-2]}l"

            def close():
                q, r = self.pose(mate)
                want = q + r @ np.array([2 * HALF_SPAN + APEX_GAP, 0, 0])
                e = self._pose_error(name, want)()
                m = math.atan2(r[1, 0], r[0, 0])
                t = math.asin(np.clip(r[0, 2], -1, 1))
                e[3] -= m
                e[4] -= t
                return e

            level = self.state.copy()
            level[2] += close()[2] * -1
            self.move(level, speed=0.12)
            shut = self.state.copy()
            shut[0] -= close()[0]
            self.move(shut, speed=0.08)
            self.survey(close, seconds=2.0)
            self.bolt(joint)
            self.hold(0.8)
        slip = self.release()
        self._placed(name, slip)

    def rafter(self, frame):
        left, right = f"rafter_{frame}l", f"rafter_{frame}r"
        self.event(f"Lift the joined rafter onto frame {frame.upper()}")

        def centre():
            a, ra = self.pose(left)
            b, rb = self.pose(right)
            ca = a + ra @ np.array([HALF_SPAN, 0, 0])
            cb = b + rb @ np.array([-HALF_SPAN, 0, 0])
            r = (ra + rb) / 2
            yaw = math.atan2((b - a)[1], (b - a)[0])
            return (ca + cb) / 2, yaw, math.asin(np.clip(r[0, 2], -1, 1))

        c, yaw, tilt = centre()
        grip = self.rafter_state(c, yaw, tilt)
        rise = self.state.copy()
        rise[2] = grip[2] + 0.9
        self.move(rise)
        self.move(grip + [0, 0, 0.9, 0, 0, 0, 0, 0])
        self.clamp([left, right], grip)
        self.lift_and_check()
        start = self.state.copy()
        start[2] += 1.4
        self.move(start)
        self.allowed.discard("site")

        def target():
            a = self.points(f"column_{frame}l", self.joints[f"column_{frame}l_knee"].other_points)
            b = self.points(f"column_{frame}r", self.joints[f"column_{frame}r_knee"].other_points)
            z = self.joints[f"column_{frame}l_knee"].other_points
            drop = (a[:, 2] + b[:, 2]).mean() / 2 - np.mean([p[2] for p in z])
            yaw = math.atan2(b[:, 1].mean() - a[:, 1].mean(), b[:, 0].mean() - a[:, 0].mean())
            tilt = -math.atan2(b[:, 2].mean() - a[:, 2].mean(), b[:, 0].mean() - a[:, 0].mean())
            return np.r_[(a.mean(axis=0) + b.mean(axis=0))[:2] / 2, drop], yaw, tilt

        def error(shift):
            def inner():
                miss = []
                for part, tag in ((left, "l"), (right, "r")):
                    j = self.joints[f"column_{frame}{tag}_knee"]
                    mine = self.points(j.part, j.points).mean(axis=0)
                    miss.append(mine - self.points(j.other, j.other_points).mean(axis=0) - shift)
                a, b = miss
                span = 2 * HALF_SPAN
                return [*((a + b) / 2), (b - a)[1] / span, -(b - a)[2] / span]

            return inner

        w, wy, wt = target()
        # Come in beside the frame at full height, then slide between the columns.
        side = self.rafter_state(w + [0, 0.75, 0.0], wy, wt)
        self.move(side, speed=0.6)
        self.survey(error(np.array([0, 0.75, 0.0])), seconds=3.5)
        inside = self.state.copy()
        inside[1] -= 0.75
        self.allowed |= {f"column_{frame}l", f"column_{frame}r"}
        self.move(inside, speed=0.12)
        self.survey(error(np.zeros(3)), seconds=2.5)
        self.bolt(f"column_{frame}l_knee")
        self.bolt(f"column_{frame}r_knee")
        self.hold(1.0)
        slip = self.release()
        for n in (left, right):
            self._placed(n, slip)

    def beam(self, name):
        p = self.parts[name]
        self.event(f"Set {label(name)}")
        _, dyaw, _ = p.store
        self.clamp([name], self.grip_state(name, dyaw=dyaw))
        self.lift_and_check()
        self.raise_to(8.0)
        joints = [f"{name}_a", f"{name}_b"]

        def seat():
            ends = []
            for j in joints:
                q = self.joints[j]
                ends.append(self.points(q.other, q.other_points).mean(axis=0))
            c = (ends[0] + ends[1]) / 2
            d = ends[1] - ends[0]
            return c, math.atan2(-d[0], d[1])

        c, yaw = seat()
        self.move(self.grip_state(name, c + [0, 0, 0.45], dyaw=yaw))
        near = c + [0, 0, 0.05]
        self.move(self.grip_state(name, near, dyaw=yaw), speed=0.4)
        full = self._pose_error(name, near, yaw)
        self.survey(lambda: full()[:4], seconds=2.5)
        down = self.state.copy()
        down[2] -= 0.0495
        self.allowed |= {self.joints[j].other for j in joints}
        self.move(down, speed=0.12)
        self.hold(0.4)
        for j in joints:
            self.bolt(j)
        self.hold(0.6)
        slip = self.release()
        up = self.state.copy()
        up[2] += 0.5
        self.move(up)
        self._placed(name, slip)

    def _placed(self, name, slip):
        self.receipts.append({"part": name, "grip_slip_mm": round(slip * 1000, 2)})

    def sequence(self):
        self.hold(0.5)
        for f in ("a", "b"):
            self.column(f"column_{f}l")
            self.column(f"column_{f}r")
            self.half_rafter(f"rafter_{f}l", True)
            self.half_rafter(f"rafter_{f}r", False)
            self.rafter(f)
        for i in range(4):
            for tag in ("l", "r"):
                self.beam(f"beam_{tag}{i}")
        park = np.array([0.0, 2.9, 8.2, 0.0, 0.0, 0.6, 0.0, 0.0])
        self.move(park)
        self.brace()
        self.event("First bay standing")
        self.hold(3.0)
        self.check_rods()

    # Bracing ------------------------------------------------------------------------------

    def rod_ends(self, name):
        rod = self.rods[name]
        return [self.points(part, [p])[0] for part, p in zip(rod.parts, rod.points)]

    def rod_length(self, name):
        a, b = self.rod_ends(name)
        return float(np.linalg.norm(b - a))

    def rod_tension(self, name, data=None):
        """Pull in a rod, from its live length. A slack rod carries nothing."""
        t, d = self.tendon[name], data or self.data
        stretch = d.ten_length[t] - self.model.tendon_lengthspring[t, 1]
        return float(max(0.0, stretch) * self.model.tendon_stiffness[t])

    def rod_blocked(self, name):
        """Name of anything within the clearance around a rod's line, or None."""
        a, b = self.rod_ends(name)
        length = np.linalg.norm(b - a)
        along = (b - a) / length
        across = np.cross(along, [0, 0, 1])
        across /= np.linalg.norm(across)
        up = np.cross(along, across)
        hit = np.array([-1], np.int32)
        # The rod starts and ends in a web, so the first and last 3 cm are left out.
        groups = np.array([1, 1, 1, 1, 0, 0], np.uint8)
        around = [(0.0, 0.0)] + [
            (math.cos(k * math.pi / 4), math.sin(k * math.pi / 4)) for k in range(8)
        ]
        for c, s in around:
            start = a + 0.03 * along + (ROD_RADIUS + ROD_CLEAR) * (c * across + s * up)
            reach = mujoco.mj_ray(self.model, self.data, start, along, groups, 1, -1, hit)
            if 0 <= reach < length - 0.06:
                return self.owner[hit[0]]
        return None

    def brace(self, done=()):
        """Fit an X of rods in both walls, then both roof slopes, and draw each one taut.

        `done` names panels somebody has already braced.
        """
        for panel in dict.fromkeys(r.panel for r in self.rods.values()):
            if panel in done:
                continue
            pair = [n for n, r in self.rods.items() if r.panel == panel]
            place = label(panel)
            self.event(f"Fit the rods in {place}")
            self.hold(1.0)
            off = self._check_panel(pair)
            before = {n: self.pose(n)[0] for n in self.steel}
            for name in pair:
                self.fit_rod(name, self.rod_length(name))
            self.event(f"Tighten the rods in {place}")
            self._draw_up(pair)
            self.accept_rods(pair, off, before)

    def fit_rod(self, name, natural):
        """From here on the rod resists being stretched past its `natural` length."""
        t = self.tendon[name]
        self.model.tendon_lengthspring[t, 1] = natural
        self.model.tendon_damping[t] = ROD_DAMPING
        self.event(f"fitted {name}", fitted=name)

    def _holds(self, name):
        return abs(self.rod_tension(name) - ROD_TENSION) <= 0.05 * ROD_TENSION

    def check_rods(self):
        """Stop unless every rod still holds its tension now that the whole bay has settled."""
        for name in self.rods:
            if not self._holds(name):
                self._fail(f"{name} ended at {self.rod_tension(name) / 1000:.2f} kN")

    def accept_rods(self, pair, off, before):
        """Check that both rods of an X hold their tension, and record them."""
        for name in pair:
            if not self._holds(name):
                pull = self.rod_tension(name)
                self._fail(f"{name} holds {pull / 1000:.2f} kN, not {ROD_TENSION / 1000:.0f}")
        moved = max(float(np.linalg.norm(self.pose(n)[0] - p)) for n, p in before.items())
        if moved >= ROD_PULL_LIMIT:
            self._fail(f"tightening {label(pair[0][:-1])} moved steel by {moved * 1000:.2f} mm")
        for name, error in zip(pair, off):
            self.receipts.append(
                {
                    "rod": name,
                    "length_m": round(self.rod_length(name), 4),
                    "off_drawn_length_mm": round(error * 1000, 3),
                    "tension_kN": round(self.rod_tension(name) / 1000, 3),
                    "steel_moved_mm": round(moved * 1000, 3),
                }
            )

    def _check_panel(self, pair, paths=True):
        """Stop unless both rods have a clear way and the panel is square; return length errors.

        Equal diagonals mean a square panel. The rods of an X are drawn 1.5 in apart, so each is
        compared with its own drawn length. `paths` is off when the rods are already hanging.
        """
        for name in pair:
            blocked = paths and self.rod_blocked(name)
            if blocked:
                self._fail(f"{name} would touch {blocked}")
        off = [self.rod_length(n) - self._drawn(n) for n in pair]
        if abs(off[0] - off[1]) > SQUARE:
            place = label(self.rods[pair[0]].panel)
            self._fail(f"{place} is out of square by {abs(off[0] - off[1]) * 1000:.1f} mm")
        return off

    def _drawn(self, name):
        a, b = (np.array(p) for p in self.rods[name].points)
        return float(np.linalg.norm(b + [0, BAY, 0] - a))

    def _draw_up(self, pair):
        """Turn both nuts together until each rod holds its tension with the steel at rest."""
        dt = self.model.opt.timestep
        for step in range(round(6.0 / dt)):
            aim = ROD_TENSION * min(1.0, step * dt / 3.0)
            for name in pair:
                t = self.tendon[name]
                rate = 5.0 * (aim - self.rod_tension(name)) / self.model.tendon_stiffness[t]
                self.model.tendon_lengthspring[t, 1] -= rate * dt
            self.step(self.state)

    # Acceptance ---------------------------------------------------------------------------

    def push_test(self, bolted=True, force=2000.0, seconds=2.0):
        """Push one eave along the building on a copied state; return its movement in metres."""
        return self._push(self.eq if bolted else (), bolted, force, seconds)[0]

    def sway_test(self, braced=True, force=5000.0, seconds=2.0):
        """The same push on a pin-jointed bay, where only bracing can resist the lean.

        Anchor nuts come off, and roof beams may pivot on their bolts instead of prying against
        their seats, which rigid steel does far too well. Returns the eave's movement in metres
        and the largest rod tension in newtons.
        """
        m = self.model
        beams = [i for i in range(m.ngeom) if self.owner[i].startswith("beam")]
        masks = m.geom_contype.copy(), m.geom_conaffinity.copy()
        m.geom_contype[beams] = m.geom_conaffinity[beams] = 0
        if not braced:
            # Rods lying in their brackets would still catch the frames, so they come out too.
            loose = [i for i in range(m.ngeom) if self.owner[i].startswith("rod_")]
            m.geom_contype[loose] = m.geom_conaffinity[loose] = 0
        kept = [j for j in self.eq if not j.endswith("_base")]
        frames = self.sway["braced" if braced else "unbraced"] = []
        result = self._push(kept, braced, force, seconds, frames)
        m.geom_contype[:], m.geom_conaffinity[:] = masks
        return result

    def _push(self, joints, braced, force, seconds, record=None):
        m, d = self.model, mujoco.MjData(self.model)
        mujoco.mj_copyData(d, m, self.data)
        for name, constraints in self.eq.items():
            if name not in joints:
                d.eq_active[constraints] = 0
        nuts = m.tendon_lengthspring.copy(), m.tendon_damping.copy()
        if not braced:
            m.tendon_lengthspring[:, 1], m.tendon_damping[:] = ROD_SLACK, 0.0
        b = self.body["column_al"]
        point = np.array([0, 0, top(10) * IN])
        before = d.xpos[b] + d.xmat[b].reshape(3, 3) @ point
        tension = 0.0
        for step in range(round(seconds / m.opt.timestep)):
            if record is not None and step % 4 == 0:
                record.append(np.r_[d.time, d.qpos].astype(np.float32))
            d.xfrc_applied[b, :3] = (0, -force, 0)
            arm = d.xpos[b] + d.xmat[b].reshape(3, 3) @ point - d.xipos[b]
            d.xfrc_applied[b, 3:] = np.cross(arm, (0, -force, 0))
            mujoco.mj_step(m, d)
            tension = max(tension, *(self.rod_tension(n, d) for n in self.rods))
        after = d.xpos[b] + d.xmat[b].reshape(3, 3) @ point
        m.tendon_lengthspring[:], m.tendon_damping[:] = nuts
        return float(np.linalg.norm(after - before)), tension

    def report(self):
        worst = {}
        for n in self.steel:
            p, r = self.pose(n)
            tilt = math.degrees(math.acos(np.clip(r[2, 2], -1, 1)))
            worst[n] = {"lean_deg": round(tilt, 4)}
        speed = max(
            np.abs(self.data.qvel[self.model.joint(f"free_{n}").dofadr[0] :][:6]).max()
            for n in self.steel
        )
        braced, tension = self.sway_test()
        unbraced, _ = self.sway_test(False)
        return {
            "seed": self.seed,
            "simulated_seconds": round(float(self.data.time), 1),
            "joints_bolted": int(sum("joint" in r for r in self.receipts)),
            "joints_total": len(self.joints),
            "peak_load_moment_kNm": round(self.peak_moment, 1),
            "min_tipping_margin_m": round(self.min_margin, 2),
            "part_masses_kg": {
                n: round(float(self.model.body_mass[self.body[n]]), 1) for n in self.steel
            },
            "residual_speed": float(speed),
            "push_bolted_mm": round(self.push_test() * 1000, 3),
            "push_unbolted_mm": round(self.push_test(False) * 1000, 1),
            "rods_tight": int(sum(self._holds(n) for n in self.rods)),
            "rods_total": len(self.rods),
            "sway_braced_mm": round(braced * 1000, 3),
            "sway_unbraced_mm": round(unbraced * 1000, 1),
            "sway_peak_rod_kN": round(tension / 1000, 2),
            "rod_yield_kN": round(ROD_YIELD / 1000, 1),
            "lean": worst,
            "receipts": self.receipts,
            "events": self.events,
        }


def label(name):
    side = {"l": "left", "r": "right"}
    if name.startswith("rod_"):
        _, kind, tag = name.split("_")
        if len(tag) == 2:  # one rod rather than its panel
            order = ("first", "second")[int(tag[1])]
            return f"the {order} {side[tag[0]]} {kind} rod"
        return f"the {side[tag[0]]} {'wall' if kind == 'wall' else 'roof slope'}"
    kind, tag = name.split("_")
    if kind == "beam":
        place = "eave beam" if tag[1] == "0" else f"roof beam {tag[1]}"
        return f"the {side[tag[0]]} {place}"
    noun = "column" if kind == "column" else "half-rafter"
    return f"the {side[tag[1]]} {noun}, frame {tag[0].upper()}"
