"""Shared dynamic workbench. Arm i moves block i to the next pad, concurrently."""

import math
from dataclasses import dataclass, replace
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from workshop.robotics.adapter import HOME, MotionError, _min_jerk
from workshop.robotics.panda import load_panda
from workshop.robotics.scene import _add_arm, _scene_skeleton, values
from workshop.scenes import SCENE_001


@dataclass(frozen=True)
class Layout:
    n: int
    pitch: float
    seed: int = 0
    shape: str = "ring"
    depth: float = 0.355

    def geometry(self):
        if not np.isfinite(self.pitch) or self.pitch <= 0:
            raise ValueError("Pitch must be positive")
        if self.n < 4 or self.shape not in ("ring", "oval", "jitter"):
            raise ValueError("Use at least four arms on a ring, oval or jitter layout")
        rng = np.random.default_rng(self.seed)
        phi = np.arange(self.n) * 2 * np.pi / self.n
        radius = self.pitch / (2 * np.sin(np.pi / self.n))
        base = np.column_stack((np.cos(phi), np.sin(phi))) * radius
        if self.shape == "oval":
            base *= [1.13, 0.87]
        if self.shape == "jitter":
            base += rng.uniform(-0.045, 0.045, base.shape)
        yaw = phi + np.pi
        if self.shape != "ring":
            yaw += rng.uniform(-0.12, 0.12, self.n)
        edge = (np.roll(base, -1, axis=0) + base) / 2
        inward = phi + np.pi + np.pi / self.n
        vec = np.column_stack((np.cos(inward), np.sin(inward)))
        pads = edge + self.depth * vec
        if self.shape != "ring":
            pads += rng.uniform(-0.035, 0.035, pads.shape)
            inward += rng.uniform(-0.16, 0.16, self.n)
        return base, yaw, pads, inward


def plan(layout, solver, observed_xy=None):
    base, yaw, pads, angles = layout.geometry()
    paths = []
    for i in range(layout.n):
        x, y = np.cos(yaw[i]), np.sin(yaw[i])
        path = [HOME]
        for j in (i, i - 1):
            point = observed_xy[i] if j == i and observed_xy is not None else pads[j]
            p = np.array([[x, y], [-y, x]]) @ (point - base[i])
            angle = math.remainder(angles[j] - yaw[i], 2 * math.pi)
            for h in (0.215, 0.026, 0.215):
                q = solver.solve_ik([*p, h], angle, start=path[-1], allow_fallback=False)
                path.append(q)
            path.append(HOME)
        paths.append(path)
        if layout.shape == "ring" and observed_xy is None:
            return np.tile(np.array(path)[:, None, :], (1, layout.n, 1))
    return np.swapaxes(paths, 0, 1)


def station_xml(layout, visual=False):
    base, yaw, _, _ = layout.geometry()
    root = _scene_skeleton(SCENE_001)
    root.find("size").attrib.clear()
    root.find("size").set("memory", "128M")
    root.find("option").set("jacobian", "sparse")
    world = root.find("worldbody")
    extent = np.max(np.abs(base)) + 0.32
    root.find("statistic").attrib.update(center="0 0 0.2", extent=str(extent * 2))
    ET.SubElement(
        world,
        "geom",
        name="bench",
        type="box",
        pos="0 0 -0.04",
        size=values([extent, extent, 0.04]),
        material="bench_mat",
    )
    for i in range(layout.n):
        prefix = f"p{i}_"
        parts = load_panda(prefix)
        # Share immutable mesh and material definitions; bodies retain individual joints.
        for parent in parts.bodies[0].iter("body"):
            for geom in parent.findall("geom"):
                if not visual and geom.get("class") == prefix + "visual":
                    parent.remove(geom)
                    continue
                for attr in ("mesh", "material"):
                    if geom.get(attr):
                        geom.set(attr, "p0_" + geom.get(attr).removeprefix(prefix))
        if i:
            parts.assets.clear()
        parts.bodies[0].attrib.update(pos=values([*base[i], 0]), euler=values([0, 0, yaw[i]]))
        _add_arm(
            root, replace(SCENE_001.arms[0], prefix=prefix, id=f"p{i}"), parts, "1.8 0.06 0.003"
        )
    if not visual:
        used = {g.get("mesh") for g in world.iter("geom")}
        assets = root.find("asset")
        for item in assets.findall("mesh"):
            if item.get("name") not in used:
                assets.remove(item)
    return root


def build(layout, visual=False):
    root = station_xml(layout, visual)
    world = root.find("worldbody")
    _, _, pads, angles = layout.geometry()
    for i, p in enumerate(pads):
        ET.SubElement(
            world,
            "geom",
            type="box",
            pos=values([*p, 0.0001]),
            size=".065 .065 .0001",
            rgba=".12 .49 .47 1",
            contype="0",
            conaffinity="0",
        )
        b = ET.SubElement(
            world,
            "body",
            name=f"block{i}",
            pos=values([*p, 0.0251]),
            euler=values([0, 0, angles[i]]),
        )
        ET.SubElement(b, "freejoint")
        ET.SubElement(
            b,
            "geom",
            name=f"payload{i}",
            type="box",
            size=".025 .025 .025",
            mass=".08",
            rgba=(".98 .54 .12 1" if i % 2 else ".22 .77 .98 1"),
            solref=".004 1",
        )
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Relay:
    def __init__(self, layout, visual=False):
        self.layout = layout
        self.m = build(layout, visual)
        self.d = mujoco.MjData(self.m)
        self.s = mujoco.MjData(self.m)
        self.n = layout.n
        self.ids = np.array([self.m.body(f"block{i}").id for i in range(self.n)])
        self.fingers = np.array(
            [
                [self.m.body(f"p{i}_{side}_finger").id for side in ("left", "right")]
                for i in range(self.n)
            ]
        )

        self.targets = np.roll(layout.geometry()[2], 1, axis=0)
        # Body pair allow list. Static root links are welded to the bench.
        self.allowed = np.eye(self.m.nbody, dtype=bool)
        self.allowed[0, self.ids] = True
        self.allowed = self.allowed | self.allowed.T

    def contacts(self, d):
        pair = self.m.geom_bodyid[d.contact.geom]
        bad = ~self.allowed[pair[:, 0], pair[:, 1]]
        if np.any(bad):
            i, j = pair[np.argmax(bad)]
            raise MotionError(f"collision: {self.m.body(i).name} / {self.m.body(j).name}")
        return pair

    def held(self, pair):
        touch = np.zeros_like(self.allowed)
        touch[pair[:, 0], pair[:, 1]] = True
        return (touch | touch.T)[self.ids[:, None], self.fingers].all(axis=1)

    def run(self, path, capture=None, min_time=1.45, rounds=1, feedback_solver=None):
        """Reset once. The next arm must grasp the actual block left by its neighbor."""
        if rounds < 1 or not np.isfinite(min_time) or min_time <= 0:
            raise ValueError("Expected positive rounds and minimum time")
        if path.shape != (9, self.n, 7) or not np.isfinite(path).all():
            raise ValueError("Invalid relay path")
        if not (np.allclose(path[0], HOME) and np.allclose(path[-1], HOME)):
            raise ValueError("Relay paths must return home")
        limits = self.m.jnt_range[: 9 * self.n].reshape(self.n, 9, 2)[:, :7]
        if np.any(path < limits[:, :, 0]) or np.any(path > limits[:, :, 1]):
            raise MotionError("joint limits")
        self.completed = 0
        self.errors = []
        self.allowed[self.ids[:, None], self.fingers] = False
        self.allowed[self.fingers, self.ids[:, None]] = False
        self.ids = np.array([self.m.body(f"block{i}").id for i in range(self.n)])
        for cycle in range(rounds):
            if cycle:
                self.allowed[self.ids[:, None], self.fingers] = False
                self.allowed[self.fingers, self.ids[:, None]] = False
                self.ids = np.roll(self.ids, -1)
            self.allowed[self.ids[:, None], self.fingers] = True
            self.allowed[self.fingers, self.ids[:, None]] = True
            if cycle and feedback_solver is not None:
                self.stage = "replan"
                self.placed = self.lifted = 0
                self.max_error = None
                path = plan(self.layout, feedback_solver, self.d.xpos[self.ids, :2])
            self._cycle(path, capture, min_time)
            self.completed += 1
            self.errors.append(self.max_error)
        return max(self.errors)

    def _cycle(self, path, capture, min_time):
        n, m, d = self.n, self.m, self.d
        if not self.completed:
            mujoco.mj_resetData(m, d)
        q = d.qpos[: 9 * n].reshape(n, 9)
        ctrl = d.ctrl.reshape(n, 8)
        if not self.completed:
            q[:, :7] = ctrl[:, :7] = HOME
            q[:, 7:] = 0.04
            ctrl[:, 7] = 255
        self.lifted = 0
        self.stage = "initial"
        self.max_error = None
        self.placed = 0

        def advance(steps, carry=False):
            for _ in range(steps):
                mujoco.mj_step(m, d, nstep=5)
                if d.warning.number.any() or not np.isfinite(d.qpos).all():
                    raise MotionError("simulation warning")
                pairs = self.contacts(d)
                if carry and not self.held(pairs).all():
                    raise MotionError("lost grip")
                if capture:
                    capture(self)

        advance(25)
        for k, (start, end) in enumerate(zip(path[:-1], path[1:], strict=True), 1):
            self.stage = [
                "approach",
                "descend",
                "lift",
                "inbound",
                "outbound",
                "lower",
                "withdraw",
                "home",
            ][k - 1]
            delta = end - start
            span = np.max(np.abs(delta))
            count = math.ceil(max(min_time, span * 1.875 / 1.2, math.sqrt(span * 5.78 / 6)) * 100)
            # Synchronized scratch sweep, including each carried block.
            s = self.s
            s.qpos[:] = d.qpos
            carrying = 3 <= k <= 6
            if carrying:
                sites = np.array([m.site(f"p{i}_grasp").id for i in range(n)])
                rotations = d.site_xmat[sites].reshape(n, 3, 3)
                offset = (
                    rotations.transpose(0, 2, 1)
                    @ (d.xpos[self.ids] - d.site_xpos[sites])[..., None]
                )
                relative = rotations.transpose(0, 2, 1) @ d.xmat[self.ids].reshape(n, 3, 3)
            begin = q[:, :7].copy()
            for u in np.linspace(0, 1, max(12, math.ceil(np.max(abs(end - begin)) / 0.025)) + 1):
                s.qpos[: 9 * n].reshape(n, 9)[:, :7] = begin + (end - begin) * u
                if carrying:
                    mujoco.mj_kinematics(m, s)
                    rot = s.site_xmat[sites].reshape(n, 3, 3)
                    objs = s.qpos[9 * n :].reshape(n, 7)
                    objs = np.roll(objs, -self.completed, axis=0)
                    objs[:, :3] = s.site_xpos[sites] + (rot @ offset)[..., 0]
                    for obj, r in zip(objs, rot @ relative, strict=True):
                        mujoco.mju_mat2Quat(obj[3:], r.ravel())
                    s.qpos[9 * n :] = np.roll(objs, self.completed, axis=0).ravel()
                mujoco.mj_forward(m, s)
                self.contacts(s)
            for j in range(1, count + 1):
                ctrl[:, :7] = start + delta * _min_jerk(j / count)
                advance(1, carrying)
            advance(30, carrying)
            if k == 2:
                self.stage = "grasp"
                ctrl[:, 7] = 0
                advance(40)
                if not self.held(self.contacts(d)).all():
                    raise MotionError("missing bilateral grasp")
            if k == 3:
                self.lifted = int(np.sum(d.xpos[self.ids, 2] > 0.17))
                if self.lifted != n:
                    raise MotionError("insufficient lift")
            if k == 6:
                self.stage = "release"
                ctrl[:, 7] = 255
                advance(45)
        self.stage = "settle"
        advance(100)
        pairs = self.contacts(d)
        if np.isin(pairs, self.fingers).any():
            raise MotionError("incomplete release")
        supported = np.isin(self.ids, pairs[(pairs == 0).any(axis=1)].ravel())
        xy = np.linalg.norm(d.xpos[self.ids, :2] - self.targets, axis=1)
        vel = d.qvel[9 * n :].reshape(n, 6)
        good = (
            supported
            & (xy < 0.013)
            & (np.abs(d.xpos[self.ids, 2] - 0.025) < 0.004)
            & (d.xmat[self.ids, 8] > 0.98)
            & (np.linalg.norm(vel[:, :3], axis=1) < 0.015)
            & (np.linalg.norm(vel[:, 3:], axis=1) < 0.1)
            & ~self.held(pairs)
        )
        self.placed = int(good.sum())
        self.max_error = float(xy.max())
        if self.placed != n:
            raise MotionError("placement verification")
        return self.max_error
