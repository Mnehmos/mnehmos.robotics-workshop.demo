"""Event-driven tool kitting on shared neighboring bays."""

import math
from dataclasses import dataclass, replace
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from workshop.robotics.adapter import HOME, MotionError, _min_jerk
from workshop.robotics.dispatch import features, predict, speed
from workshop.robotics.relay import station_xml
from workshop.robotics.scene import _accent, _tool_body, values
from workshop.scenes import SCENE_002
from workshop.world.catalog import rest_half_height
from workshop.world.models import ToolSpec


@dataclass
class Job:
    bay: int
    tool: ToolSpec
    source: np.ndarray
    goal: np.ndarray
    yaw: float
    initial_angle: float
    release: int


def orders(layout):
    _, _, mid, angles = layout.geometry()
    rng = np.random.default_rng(layout.seed + 5000)
    jobs = []
    for i, (p, yaw) in enumerate(zip(mid, angles, strict=True)):
        f = np.array([math.cos(yaw), math.sin(yaw)])
        side = np.array([-f[1], f[0]])
        flip = rng.choice([-1, 1])
        types = (f"wrench_m{rng.integers(8, 20)}", "level_230")
        for j, name in enumerate(types):
            spec = replace(SCENE_002.tool(name), id=f"bay{i}_{name}")
            source = (
                p - 0.185 * f + (2 * j - 1) * 0.078 * flip * side + rng.uniform(-0.006, 0.006, 2)
            )
            goal = p + 0.154 * f + (2 * j - 1) * 0.078 * side
            jobs.append(
                Job(
                    i,
                    spec,
                    source,
                    goal,
                    yaw,
                    yaw + rng.uniform(-0.09, 0.09),
                    int(rng.integers(40, 1350)),
                )
            )
    return jobs


def build_shop(layout, jobs, visual=False, obstruction=False):
    root = station_xml(layout, visual)
    world = root.find("worldbody")
    asset = root.find("asset")
    ET.SubElement(root.find("default"), "geom", conaffinity="3")
    world.find("geom[@name='bench']").set("conaffinity", "1")
    default = ET.SubElement(root.find("default"), "default", {"class": "tool"})
    ET.SubElement(
        default,
        "geom",
        type="box",
        material="steel",
        friction="1.3 0.02 0.002",
        condim="4",
        solref="0.004 1",
        solimp="0.95 0.99 0.001",
        density="2200",
    )
    base, _, pads, yaws = layout.geometry()
    for i, (p, angle) in enumerate(zip(pads, yaws, strict=True)):
        ET.SubElement(
            world,
            "geom",
            name=f"divider{i}",
            type="box",
            pos=values([*p, 0.034]),
            size=".006 .155 .034",
            euler=values([0, 0, angle]),
            rgba=".88 .38 .08 1",
        )
    if obstruction:
        # A fixture in the approach corridor of one owner, reachable from the other side.
        pos = 0.48 * base[0] + 0.52 * jobs[0].source
        ET.SubElement(
            world,
            "geom",
            name="fixture",
            type="cylinder",
            size=".029 .195",
            pos=values([*pos, 0.195]),
            rgba=".88 .17 .12 1",
        )
    for j, job in enumerate(jobs):
        spec = job.tool
        _accent(asset, spec.id, j % 2)
        _tool_body(
            world, spec, (*job.source, rest_half_height(spec) + 0.001), spec.id, ring_bits=(2, 3)
        )
        world.find(f"body[@name='{spec.id}']").set("euler", values([0, 0, job.initial_angle]))
        slot = ET.SubElement(
            world,
            "body",
            name=f"tray{j}",
            pos=values([*job.goal, 0]),
            euler=values([0, 0, job.yaw]),
        )
        half = spec.length / 2 + 0.012
        ET.SubElement(
            slot,
            "geom",
            name=f"support{j}",
            type="box",
            size=values([half, 0.048, 0.006]),
            pos="0 0 .006",
            material="rack_mat",
            conaffinity="1",
        )
        for sign in [-1, 1]:
            ET.SubElement(
                slot,
                "geom",
                type="box",
                size=".003 .037 .006",
                pos=values([sign * (half - 0.003), 0, 0.018]),
                material="accent_" + spec.id,
            )
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Shop:
    def __init__(self, layout, solver, obstruction=False):
        self.layout = layout
        self.solver = solver
        self.jobs = orders(layout)
        self.m = build_shop(layout, self.jobs, obstruction=obstruction)
        self.d = mujoco.MjData(self.m)
        self.s = mujoco.MjData(self.m)
        self.n = n = layout.n
        self.base, self.yaw, _, _ = layout.geometry()
        self.ctrl = self.d.ctrl.reshape(n, 8)
        q = self.d.qpos[: 9 * n].reshape(n, 9)
        self.ctrl[:, :7] = q[:, :7] = HOME
        self.ctrl[:, 7] = 255
        q[:, 7:] = 0.04
        self.ids = np.array([self.m.body(job.tool.id).id for job in self.jobs])
        self.fingers = np.array(
            [
                [self.m.body(f"p{i}_{side}_finger").id for side in ("left", "right")]
                for i in range(n)
            ]
        )
        self.sites = np.array([self.m.site(f"p{i}_grasp").id for i in range(n)])
        self.allowed = np.zeros((self.m.ngeom, self.m.ngeom), bool)
        self.tools = []
        self.pads = []
        for j, body in enumerate(self.ids):
            ids = np.flatnonzero(self.m.geom_bodyid == body)
            self.tools.append(ids)
            self.allowed[ids, self.m.geom("bench").id] = True
            slot = self.m.body(f"tray{j}").id
            self.allowed[np.ix_(ids, np.flatnonzero(self.m.geom_bodyid == slot))] = True
            self.pads.append(self.m.geom(f"support{j}").id)
        self.allowed |= self.allowed.T.copy()
        self.active = {}
        self.completed = set()
        self.rejected = set()
        self.events = []
        self.decisions = []
        self.peak = 0
        self.t = 0
        self.grips = 0
        self.lifts = 0
        self.counts = [0] * n
        mujoco.mj_forward(self.m, self.d)

    def permit(self, i, j, value):
        g = np.flatnonzero(np.isin(self.m.geom_bodyid, self.fingers[i]))
        self.allowed[np.ix_(self.tools[j], g)] = value
        self.allowed[np.ix_(g, self.tools[j])] = value

    def guard(self, d):
        g = d.contact.geom
        bad = ~self.allowed[g[:, 0], g[:, 1]]
        if bad.any():
            a, b = g[np.argmax(bad)]

            def label(k):
                return self.m.geom(k).name or self.m.body(self.m.geom_bodyid[k]).name

            raise MotionError(f"collision {label(a)} / {label(b)}")

    def grip(self, i, j):
        g = self.m.geom_bodyid[self.d.contact.geom]
        return all(
            np.any(
                ((g[:, 0] == f) & (g[:, 1] == self.ids[j]))
                | ((g[:, 1] == f) & (g[:, 0] == self.ids[j]))
            )
            for f in self.fingers[i]
        )

    def verify(self, j):
        job = self.jobs[j]
        body = self.ids[j]
        xyz = self.d.xpos[body]
        r = self.d.xmat[body]
        yaw = math.atan2(r[3], r[0])
        v = self.d.qvel[9 * self.n + 6 * j : 9 * self.n + 6 * j + 6]
        pairs = self.d.contact.geom
        touches = pairs[(self.m.geom_bodyid[pairs] == body).any(axis=1)]
        return (
            np.linalg.norm(xyz[:2] - job.goal) < 0.013
            and abs(xyz[2] - 0.012 - rest_half_height(job.tool)) < 0.004
            and r[8] > 0.98
            and abs(math.remainder(yaw - job.yaw, 2 * math.pi)) < 0.12
            and np.linalg.norm(v[:3]) < 0.015
            and np.linalg.norm(v[3:]) < 0.1
            and np.any(touches == self.pads[j])
            and not np.isin(
                self.m.geom_bodyid[touches],
                self.fingers,
            ).any()
        )

    def path(self, i, j):
        job = self.jobs[j]
        c, s = math.cos(self.yaw[i]), math.sin(self.yaw[i])
        transform = np.array([[c, s], [-s, c]])
        xyz = self.d.xpos[self.ids[j]]
        r = self.d.xmat[self.ids[j]]
        path = [HOME]
        for xy, yaw, height in (
            (xyz[:2], math.atan2(r[3], r[0]), xyz[2] + 0.007),
            (job.goal, job.yaw, 0.012 + rest_half_height(job.tool) + 0.009),
        ):
            p = transform @ (xy - self.base[i])
            for z in (0.225, height, 0.225):
                path.append(
                    self.solver.solve_ik(
                        [*p, z],
                        math.remainder(yaw - self.yaw[i], math.tau),
                        start=path[-1],
                        allow_fallback=False,
                    )
                )
        path.append(HOME)
        return path

    def preflight(self, i, j, path):
        limits = self.m.jnt_range[9 * i : 9 * i + 7]
        if (
            not np.isfinite(path).all()
            or np.any(path < limits[:, 0])
            or np.any(path > limits[:, 1])
        ):
            raise MotionError("joint limits")
        s = self.s
        s.qpos[:] = self.d.qpos
        q = s.qpos[: 9 * self.n].reshape(self.n, 9)[i]
        payload = s.qpos[9 * self.n :].reshape(-1, 7)[j]
        for k, (a, b) in enumerate(zip(path[:-1], path[1:], strict=True), 1):
            if k == 3:
                q[7:] = 0.007 if "wrench" in self.jobs[j].tool.id else 0.010
                mujoco.mj_kinematics(self.m, s)
                site = s.site_xmat[self.sites[i]].reshape(3, 3)
                offset = site.T @ (s.xpos[self.ids[j]] - s.site_xpos[self.sites[i]])
                relative = site.T @ s.xmat[self.ids[j]].reshape(3, 3)
            if k == 6:
                q[7:] = 0.04
            for u in np.linspace(0, 1, 1 + math.ceil(np.max(abs(b - a)) / 0.025)):
                q[:7] = a + (b - a) * u
                if 3 <= k <= 5:
                    mujoco.mj_kinematics(self.m, s)
                    site = s.site_xmat[self.sites[i]].reshape(3, 3)
                    payload[:3] = s.site_xpos[self.sites[i]] + site @ offset
                    mujoco.mju_mat2Quat(payload[3:], (site @ relative).ravel())
                mujoco.mj_kinematics(self.m, s)
                mujoco.mj_fwdPosition(self.m, s)
                self.guard(s)

    def task(self, i, j, path):
        rate = speed(i)
        for k, (a, b) in enumerate(zip(path[:-1], path[1:], strict=True), 1):
            span = max(abs(b - a))
            ticks = math.ceil(100 * max(1.4, 1.875 * span / rate, math.sqrt(5.78 * span / 6)))
            for t in range(1, ticks + 1):
                self.ctrl[i, :7] = a + (b - a) * _min_jerk(t / ticks)
                yield
            for _ in range(30):
                yield
            if k == 2:
                self.ctrl[i, 7] = 0
                for _ in range(50):
                    yield
                if not self.grip(i, j):
                    raise MotionError(f"grasp failed {j}")
                self.grips += 1
            if 3 <= k <= 5 and not self.grip(i, j):
                raise MotionError(f"grip lost {j} at {k}")
            if k == 3:
                if self.d.xpos[self.ids[j], 2] < 0.17:
                    raise MotionError("lift too low")
                self.lifts += 1
            if k == 5:
                self.ctrl[i, 7] = 255
                for _ in range(45):
                    yield
        if not self.verify(j):
            raise MotionError(f"bad placement {j}")

    def run(self, offline=(), fail_after=None, capture=None, weights=None, prefer_own=False):
        if weights is not None and prefer_own:
            raise ValueError("Select one ranking rule")
        self.guard(self.d)
        disabled = set(offline)
        self.stopped = disabled
        for t in range(16000):
            self.t = t
            for i in list(self.active):
                j, task = self.active[i]
                try:
                    next(task)
                except StopIteration:
                    del self.active[i]
                    self.permit(i, j, False)
                    self.completed.add(j)
                    self.counts[i] += 1
                    self.events.append([t, i, j, "stored"])
                    if fail_after == i:
                        disabled.add(i)
                        self.events.append([t, i, j, "offline"])
            if len(self.completed) == len(self.jobs):
                break
            if t % 10 == 0:
                for k in range(self.n):
                    i = (k + t // 10) % self.n
                    if i in disabled or i in self.active:
                        continue
                    locked = {self.jobs[j].bay for j, _ in self.active.values()}
                    choices = sorted(
                        (self.jobs[j].release, j)
                        for bay in (i, (i - 1) % self.n)
                        for j in (2 * bay, 2 * bay + 1)
                        if self.jobs[j].release <= t
                        and bay not in locked
                        and j not in self.completed
                        and (i, j) not in self.rejected
                    )
                    if len(choices) > 1:
                        fifo = choices[0][1]
                        if prefer_own:
                            choices.sort(key=lambda item: self.jobs[item[1]].bay != i)
                        elif weights is not None:
                            choices.sort(
                                key=lambda item: (
                                    -predict(
                                        features(self.base, self.yaw, i, self.jobs[item[1]]),
                                        weights,
                                    )
                                )
                            )
                        self.decisions.append([t, i, fifo, choices[0][1]])
                    for _, j in choices:
                        self.permit(i, j, True)
                        try:
                            route = self.path(i, j)
                            self.preflight(i, j, route)
                        except MotionError as exc:
                            self.permit(i, j, False)
                            self.rejected.add((i, j))
                            self.events.append([t, i, j, str(exc)])
                            continue
                        self.active[i] = (j, self.task(i, j, route))
                        self.events.append([t, i, j, "start"])
                        break
                self.peak = max(self.peak, len(self.active))
                if not self.active and all(j.release <= t for j in self.jobs):
                    break
            self.step(capture)
        for _ in range(100):
            self.t += 1
            self.step(capture)
        return [j for j in sorted(self.completed) if self.verify(j)]

    def step(self, capture):
        mujoco.mj_step(self.m, self.d, nstep=5)
        self.guard(self.d)
        if self.d.warning.number.any():
            raise MotionError("physics warning")
        if capture:
            capture(self)
