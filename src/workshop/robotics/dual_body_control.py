"""Motion, belt exchanges, and physical checks for the dual-body robot.

`DualBodyRobot` offers semantic moves (attach a tool, return it, carry the beam). Each one
plans on scratch data, runs through position servos, and is accepted only after the live
contacts and poses confirm it. Tool and beam poses are written once, at reset.
"""

from dataclasses import dataclass, field

import mujoco
import numpy as np

from .dual_body import (
    BAY_PITCH,
    BODIES,
    CENTRELINE_X_M,
    CLAMP_SEAT,
    FORK_TOP,
    HOLSTERS,
    JAW_OPEN,
    JAW_SIDE_GAP,
    JOBS,
    PAWL_TRAVEL,
    ROOF,
    SCALE,
    SEATS_M,
    SIDES,
    Holster,
    arm_prefix,
    build_dual_body,
    tool_name,
)
from .reach_forklift import (
    AXLES_X,
    BOOM_STAGES,
    JACK_TRAVEL,
    STABILIZER_REACH,
    STABILIZER_X,
    TIP,
    WHEEL_HALF_WIDTH,
    WHEEL_RADIUS,
    WHEEL_Y,
    boom_joints,
)

READY = SCALE * np.array(
    ((0.42, 0.42, 0.22), (0.42, -0.42, 0.22))
)  # flange over the work, body frame
TUCKED = (0.0, -0.6, 0.0, -2.2, 0.0, 1.6, 0.785)  # apart from everything; planning starts here
CLEARANCE = 0.008 * SCALE  # planned gap in free motion (metres)
JOINT_SPEED = 1.5  # rad/s peak
DOCK_SPEED = 0.35
SERVO_LAG = 0.1  # s; velocity gain over position gain, the same for every Panda joint
LIFT_OFF = 0.008 * SCALE  # clears the 3.5 mm fork lip
SLIDE_OUT = 0.095 * SCALE
APPROACH = 0.07 * SCALE
BACK_OUT = 0.045 * SCALE  # frees the pommel from the bore and pawls
SEAT_GAP = 0.0012 * SCALE  # left between cap and bore roof before the pawls pull it shut
START_BACK = -3.0  # m; where the carrier starts, behind the working position
CARRY_BACK = -3.0  # m; how far it reverses with the beam up
ROOF_PICK_LIFT = 0.20  # m; bodies ride this much higher over a roof beam, clear of the rafters
ROOF_REACH = 3.0  # m; how far the boom reaches out over the rafters to set a beam
ROOF_CLEARANCE = 0.40  # m; beam above its seat while driving in


class DualBodyError(RuntimeError):
    """A plan, motion, or physical check failed; the run stops here."""


class ArmsCross(DualBodyError):
    """No order lets these arms make their planned moves. Raised before any of them starts."""


@dataclass
class Arm:
    body: str
    side: str
    qpos: np.ndarray
    dofs: np.ndarray
    actuators: np.ndarray
    limits: np.ndarray
    flange: int
    pawls: tuple[int, int]
    bodies: frozenset[int]
    attached: str | None = None
    grip: tuple[np.ndarray, np.ndarray] | None = None  # tool pose in the flange frame
    clear_of_belt: np.ndarray | None = None  # posture just after the last belt exit

    # Extra servo command that cancels the sag a carried tool causes, measured at rest.
    trim: np.ndarray = field(default_factory=lambda: np.zeros(7))

    @property
    def id(self) -> str:
        return f"{self.body}_{self.side}"

    @property
    def prefix(self) -> str:
        return arm_prefix(self.body, self.side)


@dataclass
class Move:
    """A dense joint path for one arm, with the contacts it is allowed to make."""

    arm: Arm
    path: np.ndarray
    speed: float = JOINT_SPEED
    allowed: frozenset[frozenset[int]] = field(default_factory=frozenset)
    clock: np.ndarray | None = None  # shared by hands that must stay in step on one piece


def _rotation_error(target: np.ndarray, current: np.ndarray) -> np.ndarray:
    quat, out = np.zeros(4), np.zeros(3)
    mujoco.mju_mat2Quat(quat, (target @ current.T).ravel())
    mujoco.mju_quat2Vel(out, quat, 1.0)
    return out


def _smooth(s: float) -> float:
    return s * s * s * (10 + s * (6 * s - 15))


def _densify(points, step: float = 0.02) -> np.ndarray:
    out = [np.asarray(points[0])]
    for a, b in zip(points, points[1:]):
        count = max(1, int(np.ceil(np.abs(np.subtract(b, a)).max() / step)))
        out.extend(a + (np.subtract(b, a)) * k / count for k in range(1, count + 1))
    return np.array(out)


class DualBodyRobot:
    belts = dict.fromkeys(BODIES, HOLSTERS)  # holsters each body wears
    leg_reach = STABILIZER_REACH * SCALE  # m the front stabilizers slide out

    def __init__(self, seed: int = 0, job: str = "bench"):
        self.manual = job == "manual"
        self.miss_first = False
        self.erect = job == "erect"
        self.bay = job == "bay"
        self.job = JOBS[job]
        xml = build_dual_body(job=job)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        # The planning copy reports near misses, so free motion can keep a real gap.
        self.plan_model = mujoco.MjModel.from_xml_string(xml)
        self.plan_model.geom_margin[:] = CLEARANCE / 2
        self.plan = mujoco.MjData(self.plan_model)
        self.on_step = None
        self.beam = "beam"  # body name of the beam being handled
        self.stage = "Ready"
        self.lowest_balance = np.inf
        self._beam_lifted = False
        self.receipts: list[dict] = []
        self.peak_contact_depth = 0.0
        self.arms = {f"{b}_{s}": self._arm(b, s) for b in BODIES for s in SIDES}
        self._parents = {i: self._name(self.model.body_rootid[i]) for i in range(self.model.nbody)}
        self.reset(seed)

    # -- setup ---------------------------------------------------------------------------

    def _name(self, body: int) -> str:
        return self.model.body(int(body)).name

    def _arm(self, body: str, side: str) -> Arm:
        m, p = self.model, arm_prefix(body, side)
        joints = [m.joint(f"{p}joint{i}") for i in range(1, 8)]
        root = m.body(f"{p}link0").id
        members = []
        for i in range(m.nbody):
            node = i
            while node not in (0, root):
                node = m.body_parentid[node]
            if node == root:
                members.append(i)
        return Arm(
            body,
            side,
            np.array([j.qposadr[0] for j in joints]),
            np.array([j.dofadr[0] for j in joints]),
            np.array([m.actuator(f"{p}actuator{i}").id for i in range(1, 8)]),
            np.array([j.range for j in joints]),
            m.site(f"{p}flange").id,
            tuple(m.actuator(f"{p}pawl_{k}_servo").id for k in "pn"),
            frozenset(members),
        )

    def reset(self, seed: int) -> None:
        """Seat the belt tools and lay the beam down with small seeded offsets."""
        self.seed = seed
        self.fasteners = {}
        self.held_parts = {}
        rng = np.random.default_rng(seed)
        self.receipts.clear()
        self.peak_contact_depth = 0.0
        self._rng = np.random.default_rng(seed + 1)
        self._beam_lifted = False
        mujoco.mj_resetData(self.model, self.data)
        for body in BODIES:
            for holster in self.belts[body]:
                adr = self._free(tool_name(body, holster))
                self.data.qpos[adr] += START_BACK
                self.data.qpos[adr : adr + 2] += rng.uniform(-0.0012, 0.0012, 2)
        self.data.qpos[self.model.joint("drive").qposadr[0]] = START_BACK
        self.data.ctrl[self.model.actuator("drive_servo").id] = START_BACK
        self._forks = np.zeros(2)  # commanded reach and lift, metres
        self.beam = "beam"
        for index in range(len(SEATS_M) if self.bay else 1):
            name = f"beam_{index}" if index else "beam"
            adr = self._free(name)
            if self.erect:
                continue
            self.data.qpos[adr : adr + 2] += rng.uniform((-0.015, -0.03), (0.015, 0.03))
            yaw = rng.uniform(-0.012, 0.012)
            self.data.qpos[adr + 3 : adr + 7] = (np.cos(yaw / 2), 0, 0, np.sin(yaw / 2))
        for arm in self.arms.values():
            arm.attached = arm.grip = arm.clear_of_belt = None
            arm.trim = np.zeros(7)
        for arm in self.arms.values():
            self.data.qpos[arm.qpos] = TUCKED
        mujoco.mj_forward(self.model, self.data)
        for arm in self.arms.values():
            pos, rot = self._ready_pose(arm)
            q = self._solve_free(arm, pos, rot)
            self.data.qpos[arm.qpos] = self.data.ctrl[arm.actuators] = q
        mujoco.mj_forward(self.model, self.data)
        self.hold(0.6)

    def _free(self, name: str) -> int:
        return int(self.model.joint(f"free_{name}").qposadr[0])

    def _ready_pose(self, arm: Arm):
        torso_pos, torso_rot = self.pose(f"{arm.body}_torso")
        local = np.array(READY[SIDES.index(arm.side)])
        return torso_pos + torso_rot @ local, torso_rot @ np.diag([1.0, -1.0, -1.0])

    # -- live state ----------------------------------------------------------------------

    def pose(self, body: str, data=None):
        data = data or self.data
        i = self.model.body(body).id
        return data.xpos[i].copy(), data.xmat[i].reshape(3, 3).copy()

    def flange(self, arm: Arm, data=None):
        data = data or self.data
        return (
            data.site_xpos[arm.flange].copy(),
            data.site_xmat[arm.flange].reshape(3, 3).copy(),
        )

    def _touching(self, first: str, second: str) -> bool:
        a, b = self.model.body(first).id, self.model.body(second).id
        for contact in self.data.contact[: self.data.ncon]:
            pair = {
                int(self.model.geom_bodyid[contact.geom1]),
                int(self.model.geom_bodyid[contact.geom2]),
            }
            if pair == {a, b}:
                return True
        return False

    def _tool_bodies(self, tool: str) -> frozenset[int]:
        root = self.model.body(tool).id
        return frozenset(np.flatnonzero(self.model.body_rootid == root).tolist())

    # -- collision -----------------------------------------------------------------------

    def _collision(self, model, data, depth: float, allowed) -> tuple[str, str] | None:
        """First contact deeper than `depth` that involves an arm or a carried tool."""
        groups: dict[int, int] = {}
        for index, arm in enumerate(self.arms.values()):
            for i in arm.bodies:
                groups[i] = index
            if arm.attached:
                for i in self._tool_bodies(arm.attached):
                    groups[i] = index
        for contact in data.contact[: data.ncon]:
            if contact.dist > depth:
                continue
            a = int(model.geom_bodyid[contact.geom1])
            b = int(model.geom_bodyid[contact.geom2])
            if a not in groups and b not in groups:
                continue
            pair = frozenset((int(model.body_rootid[a]), int(model.body_rootid[b])))
            if frozenset((a, b)) in allowed or pair in allowed:
                continue
            if groups.get(a) == groups.get(b):
                arm = list(self.arms.values())[groups[a]]
                tool = self._tool_bodies(arm.attached) if arm.attached else frozenset()
                wrist = self._wrist(arm)
                if {a, b} <= tool or (a in tool and b in wrist) or (b in tool and a in wrist):
                    continue
                if contact.dist > min(depth, 0.0):  # neighbouring links always sit close
                    continue
            return self._name(a), self._name(b)
        return None

    def _wrist(self, arm: Arm) -> set[int]:
        return {self.model.body(f"{arm.prefix}{n}").id for n in ("wrist", "pawl_p", "pawl_n")}

    def _dock_contacts(self, arm: Arm, holster: Holster, tool: str) -> frozenset:
        ids = self._tool_bodies(tool)
        fork = self.model.body(f"{arm.body}_{holster.name}_holster").id
        pairs = {frozenset((i, fork)) for i in ids}
        pairs |= {frozenset((i, w)) for i in ids for w in self._wrist(arm)}
        return frozenset(pairs)

    def _sync(self) -> None:
        self.plan.qpos[:] = self.data.qpos
        mujoco.mj_kinematics(self.plan_model, self.plan)
        mujoco.mj_comPos(self.plan_model, self.plan)

    def _pose_arm(self, arm: Arm, q) -> None:
        """Put one arm, and the tool it carries, at `q` on the scratch data."""
        self.plan.qpos[arm.qpos] = q
        mujoco.mj_kinematics(self.plan_model, self.plan)
        if arm.attached:
            pos, rot = self.flange(arm, self.plan)
            adr = self._free(arm.attached)
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, (rot @ arm.grip[1]).ravel())
            self.plan.qpos[adr : adr + 3] = pos + rot @ arm.grip[0]
            self.plan.qpos[adr + 3 : adr + 7] = quat
            if arm.id in self.held_parts:
                part, local, orient = self.held_parts[arm.id]
                joint = self.plan.joint(part)
                joint.qpos[:3] = pos + rot @ local
                mujoco.mju_mat2Quat(quat, (rot @ orient).ravel())
                joint.qpos[3:] = quat

    def _blocked(self, poses, depth: float, allowed=frozenset()):
        for arm, q in poses:
            self._pose_arm(arm, q)
        mujoco.mj_kinematics(self.plan_model, self.plan)
        mujoco.mj_collision(self.plan_model, self.plan)
        return self._collision(self.plan_model, self.plan, depth, allowed)

    # -- planning ------------------------------------------------------------------------

    def _ik(self, arm: Arm, pos, rot, start, iterations: int = 120):
        """Damped least squares inside the joint limits; None if it does not converge."""
        m, d = self.plan_model, self.plan
        q = np.array(start, dtype=float)
        low, high = arm.limits[:, 0] + 0.03, arm.limits[:, 1] - 0.03
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iterations):
            d.qpos[arm.qpos] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            here, facing = self.flange(arm, d)
            error = np.concatenate((pos - here, _rotation_error(rot, facing)))
            if np.linalg.norm(error[:3]) < 1e-4 * SCALE and np.linalg.norm(error[3:]) < 5e-4:
                return q
            mujoco.mj_jacSite(m, d, jacp, jacr, arm.flange)
            jac = np.vstack((jacp[:, arm.dofs] / SCALE, jacr[:, arm.dofs]))
            error[:3] /= SCALE
            step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), error)
            q = np.clip(q + step * min(1.0, 0.25 / max(np.abs(step).max(), 1e-9)), low, high)
        return None

    def _candidates(self, arm: Arm, pos, rot, count: int = 40):
        """IK solutions from the current posture and last belt exit first, then random ones."""
        low, high = arm.limits.T
        starts = [self.data.qpos[arm.qpos].copy()]
        if arm.clear_of_belt is not None:
            starts.append(arm.clear_of_belt)
        starts += list(self._rng.uniform(low + 0.2, high - 0.2, (count, 7)))
        for start in starts:
            q = self._ik(arm, pos, rot, start)
            if q is not None:
                yield q

    def _solve_free(self, arm: Arm, pos, rot):
        self._sync()
        best = None
        for q in self._candidates(arm, pos, rot):
            if self._blocked([(arm, q)], CLEARANCE) is None:
                mid = arm.limits.mean(axis=1)
                cost = np.abs((q - mid) / np.ptp(arm.limits, axis=1)).max()
                if best is None or cost < best[0]:
                    best = (cost, q)
        if best is None:
            raise DualBodyError(f"{arm.id}: no clear posture reaches {np.round(pos, 3)}.")
        return best[1]

    def _line(self, arm: Arm, start, stops, rot, allowed) -> np.ndarray | None:
        """Follow straight flange segments, or None on a jump, limit, or collision."""
        path = [np.asarray(start)]
        for a, b in zip(stops, stops[1:]):
            count = max(2, int(np.ceil(np.linalg.norm(np.subtract(b, a)) / (0.004 * SCALE))))
            for k in range(1, count + 1):
                q = self._ik(arm, a + np.subtract(b, a) * k / count, rot, path[-1], 25)
                if q is None or np.abs(q - path[-1]).max() > 0.12:
                    return None
                if self._blocked([(arm, q)], -0.0004 * SCALE, allowed):
                    return None
                path.append(q)
        return np.array(path)

    def _clear_edge(self, arm: Arm, a, b) -> bool:
        return all(self._blocked([(arm, q)], CLEARANCE) is None for q in _densify([a, b], 0.05)[1:])

    def _transit(self, arm: Arm, goal) -> np.ndarray | None:
        """Collision-free joint path: the straight one, else RRT-Connect with shortcuts."""
        start = self.data.ctrl[arm.actuators] - arm.trim
        if self._clear_edge(arm, start, goal):
            return _densify([start, goal])
        low, high = arm.limits.T
        trees = [([start], [-1]), ([np.asarray(goal)], [-1])]
        for iteration in range(1500):
            (nodes, parents), (others, other_parents) = trees
            sample = self._rng.uniform(low, high)
            near = int(np.argmin([np.linalg.norm(n - sample) for n in nodes]))
            delta = sample - nodes[near]
            new = nodes[near] + delta * min(1.0, 0.4 / np.abs(delta).max())
            if self._clear_edge(arm, nodes[near], new):
                nodes.append(new)
                parents.append(near)
                near = int(np.argmin([np.linalg.norm(n - new) for n in others]))
                while True:
                    delta = new - others[near]
                    reach = np.abs(delta).max()
                    step = others[near] + delta * min(1.0, 0.4 / max(reach, 1e-9))
                    if not self._clear_edge(arm, others[near], step):
                        break
                    others.append(step)
                    other_parents.append(near)
                    near = len(others) - 1
                    if reach <= 0.4:
                        halves = []
                        for tree in trees:
                            i, branch = len(tree[0]) - 1, []
                            while i >= 0:
                                branch.append(tree[0][i])
                                i = tree[1][i]
                            halves.append(branch)
                        joined = halves[0][::-1] + halves[1][1:]
                        if iteration % 2:
                            joined.reverse()
                        return self._shortcut(arm, joined)
            trees.reverse()
        return None

    def _shortcut(self, arm: Arm, points) -> np.ndarray:
        points = list(points)
        for _ in range(60):
            if len(points) < 3:
                break
            i, j = sorted(self._rng.choice(len(points), 2, replace=False))
            if j - i > 1 and self._clear_edge(arm, points[i], points[j]):
                del points[i + 1 : j]
        dense = _densify(points)
        kernel = np.ones(15) / 15  # round the corners, then re-check the rounded path
        padded = np.vstack((np.repeat(dense[:1], 7, 0), dense, np.repeat(dense[-1:], 7, 0)))
        rounded = np.stack([np.convolve(c, kernel, "valid") for c in padded.T], axis=1)
        clear = all(self._blocked([(arm, q)], CLEARANCE / 2) is None for q in rounded)
        return rounded if clear else dense

    def _reach_line(self, arm: Arm, options, allowed, back_out=0.0):
        """Transit plus straight segments for the first workable (stops, rotation) option.

        `back_out` is a final retreat along the wrist without the tool; its path comes third.
        """
        self._sync()
        found = []
        for stops, rot in options:
            for q in self._candidates(arm, stops[0], rot, 14):
                if self._blocked([(arm, q)], CLEARANCE, allowed):
                    continue
                travel = np.abs(q - self.data.ctrl[arm.actuators] + arm.trim).max()
                found.append((travel, len(found), q, stops, rot))
        for _, _, q, stops, rot in sorted(found, key=lambda item: item[:2]):
            line = self._line(arm, q, stops, rot, allowed)
            if line is None:
                continue
            empty = None
            if back_out:
                retreat = stops[-1] - rot[:, 2] * back_out
                tool, arm.attached = arm.attached, None
                empty = self._line(arm, line[-1], [stops[-1], retreat], rot, allowed)
                arm.attached = tool
                self._sync()
                if empty is None:
                    continue
            transit = self._transit(arm, q)
            if transit is not None:
                return transit, line, empty
        raise DualBodyError(f"{arm.id}: no clear path ({len(found)} postures tried).")

    # -- execution -----------------------------------------------------------------------

    def _step(self, allowed) -> None:
        self._advance()
        if self.on_step:
            self.on_step()
        if round(self.data.time / self.model.opt.timestep) % 5 == 0:
            hit = self._collision(self.model, self.data, -0.0005 * SCALE, allowed)
            hit = hit or self._machine_hits_work()
            if hit:
                raise DualBodyError(f"Unexpected contact: {hit[0]} with {hit[1]}.")

    def _advance(self) -> None:
        """One physics step; a scene shared with another machine overrides this."""
        if self.fasteners:
            from .erect import react

            react(self)
        mujoco.mj_step(self.model, self.data)
        if self.miss_first and self.stage == "Pinch attempt 1":
            for k in "pn":
                self.data.actuator("a_left_finger_" + k + "_servo").ctrl[0] = 0

    def _machine_hits_work(self) -> tuple[str, str] | None:
        """The forklift, girder, or a torso touching a stand or a building frame."""
        carrier = self.model.body("carrier").id
        for contact in self.data.contact[: self.data.ncon]:
            pair = [int(self.model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2)]
            names = [self._name(i) for i in pair]
            for i, other in zip(pair, reversed(names)):
                if self.model.body_rootid[i] == carrier and other.startswith(("stand_", "frame_")):
                    return self._name(i), other
        return None

    def hold(self, seconds: float, allowed=frozenset()) -> None:
        for _ in range(round(seconds / self.model.opt.timestep)):
            self._step(allowed)

    def _conflict(self, moves: list[Move]) -> bool:
        """Would these moves hit each other if they ran together?"""
        self._sync()
        allowed = frozenset().union(*(move.allowed for move in moves))
        clock = np.linspace(0, 1, max(len(move.path) for move in moves))
        for s in clock:
            poses = [(v.arm, v.path[round(s * (len(v.path) - 1))]) for v in moves]
            if self._blocked(poses, 0.0, allowed):
                return True
        return False

    def _take_turns(self, moves: list[Move]) -> list[Move]:
        """An order in which each arm can go while the others wait at their start or end."""
        self._sync()
        waiting, order = list(moves), []
        at = {id(v): v.path[0] for v in moves}
        allowed = frozenset().union(*(v.allowed for v in moves))
        while waiting:
            for move in waiting:
                rest = [(v.arm, at[id(v)]) for v in moves if v is not move]
                if all(not self._blocked([(move.arm, q), *rest], 0.0, allowed) for q in move.path):
                    at[id(move)] = move.path[-1]
                    order.append(move)
                    waiting.remove(move)
                    break
            else:
                raise ArmsCross("Arms cannot make these moves without meeting each other.")
        return order

    def run(self, moves: list[Move]) -> None:
        """Run moves together, or one side of each body at a time, or one arm at a time."""
        if len(moves) > 1 and self._conflict(moves):
            sides = [[v for v in moves if v.arm.side == side] for side in SIDES]
            if all(sides) and not any(len(g) > 1 and self._conflict(g) for g in sides):
                for group in sides:
                    self._drive(group)
                return
            for move in self._take_turns(moves):
                self._drive([move])
            return
        self._drive(moves)

    def _drive(self, moves: list[Move]) -> None:
        dt = self.model.opt.timestep
        lengths = [np.abs(np.diff(v.path, axis=0)).max(axis=1) for v in moves]
        marks = [
            np.concatenate(([0.0], np.cumsum(length))) if v.clock is None else v.clock
            for length, v in zip(lengths, moves)
        ]
        duration = max(0.3, *(1.875 * mark[-1] / v.speed for mark, v in zip(marks, moves)))
        allowed = frozenset().union(*(move.allowed for move in moves))
        previous = [move.path[0] for move in moves]
        for k in range(1, round(duration / dt) + 1):
            s = _smooth(min(1.0, k * dt / duration))
            for i, (move, mark) in enumerate(zip(moves, marks)):
                q = np.array([np.interp(s * mark[-1], mark, column) for column in move.path.T])
                # The servos damp absolute velocity, so without this lead they round off the
                # corner between sliding into a fork and lowering onto it.
                self.data.ctrl[move.arm.actuators] = (
                    q + move.arm.trim + SERVO_LAG * (q - previous[i]) / dt
                )
                previous[i] = q
            self._step(allowed)
        for move in moves:
            self.data.ctrl[move.arm.actuators] = move.path[-1] + move.arm.trim
        self.hold(0.15, allowed)
        for move in moves:
            arm = move.arm
            sag = move.path[-1] - self.data.qpos[arm.qpos]
            arm.trim = np.clip(arm.trim + sag, -0.01, 0.01) if arm.attached else np.zeros(7)

    def carriage(self, seconds: float, allowed=frozenset(), **targets: float) -> None:
        """Move machine axes smoothly.

        `reach` and `lift` move the forks in a straight line, in metres from the lowest pose.
        Other names are joints: `drive`, `a_waist`, `b_waist`, and stabilizer parts.
        """
        forks = self._forks.copy()
        goal = np.array([targets.pop("reach", forks[0]), targets.pop("lift", forks[1])])
        boom = np.any(goal != forks)
        starts, ids = {}, {}
        for name in targets:
            ids[name] = self.model.actuator(f"{name}_servo").id
            starts[name] = float(self.data.ctrl[ids[name]])
        steps = round(seconds / self.model.opt.timestep)
        for k in range(1, steps + 1):
            s = _smooth(k / steps)
            for name, i in ids.items():
                self._command(i, name, starts[name] + (targets[name] - starts[name]) * s)
            if "drive" in targets:
                turned = float(self.data.ctrl[ids["drive"]]) / (WHEEL_RADIUS * SCALE)
                for axle in ("front", "rear"):
                    for side in SIDES:
                        self.data.ctrl[self.model.actuator(f"wheel_{axle}_{side}_servo").id] = (
                            turned
                        )
            if boom:
                self._forks = forks + (goal - forks) * s
                for name, value in boom_joints(*(self._forks / SCALE)).items():
                    if name in BOOM_STAGES:
                        value *= SCALE
                    self._command(self.model.actuator(f"{name}_servo").id, name, value)
            if boom or "drive" in targets:
                self._watch_balance()
            self._step(allowed)
        self.hold(0.6 if boom or "drive" in targets else 0.3, allowed)

    def _command(self, actuator: int, name: str, value: float) -> None:
        low, high = self.model.actuator_ctrlrange[actuator]
        if not low - 1e-9 <= value <= high + 1e-9:
            raise DualBodyError(f"{name} target {value:.3f} is outside its travel.")
        self.data.ctrl[actuator] = value

    def stabilizers(self, down: bool, allowed=frozenset()) -> None:
        """Extend the front legs, then lower the pads; or the reverse."""
        reach = {f"stabilizer_{s}_reach": self.leg_reach if down else 0.0 for s in SIDES}
        jacks = {f"stabilizer_{s}_jack": JACK_TRAVEL * SCALE if down else 0.0 for s in SIDES}
        for part in (reach, jacks) if down else (jacks, reach):
            self.carriage(1.0, allowed, **part)

    def _stabilizers_down(self) -> bool:
        depth = [self.data.joint(f"stabilizer_{side}_jack").qpos[0] for side in SIDES]
        return min(depth) > 0.95 * JACK_TRAVEL * SCALE

    def drive(self, position: float, allowed=frozenset()) -> None:
        """Drive to a position along the bay (0 is at the stands), stabilizers up."""
        for side in SIDES:
            for name in ("reach", "jack"):
                if self.data.joint(f"stabilizer_{side}_{name}").qpos[0] > 0.02:
                    raise DualBodyError("The stabilizers must be up before driving.")
        distance = abs(position - float(self.data.ctrl[self.model.actuator("drive_servo").id]))
        self.lowest_balance = np.inf
        self.carriage(max(2.0, 2.2 * distance), allowed, drive=position)
        actual = float(self.data.qpos[self.model.joint("drive").qposadr[0]])
        if abs(actual - position) > 0.01:
            raise DualBodyError(f"The forklift stopped at {actual:.3f} m, not {position:.3f} m.")
        carried = [arm.attached for arm in self.arms.values() if arm.attached]
        self._receipt(
            "drive",
            "carrier",
            "all",
            position_m=round(actual, 3),
            carrying=[*carried, *([self.beam] if self._beam_lifted else [])],
            least_tipping_margin_m=round(self.lowest_balance, 3),
            slope_to_tip_deg=round(self.slope_to_tip(), 1),
            forks_raised_m=round(self.lift_height(), 2),
        )

    def lift_height(self) -> float:
        """Measured height of the forks above their lowest pose."""
        return float(self.pose("yoke")[0][2]) - SCALE * TIP[1]

    def slope_to_tip(self) -> float:
        """Ground slope, in degrees, that would put the resting machine on its tipping edge."""
        margin, height = self._balance()
        return float(np.degrees(np.arctan2(margin, height)))

    def balance(self) -> float:
        """Distance from the zero-moment point to the nearest edge of the support footprint.

        The footprint joins the four wheels, or the rear wheels and the front pads once the
        stabilizers are down. The model holds the machine upright, so this statics check, with
        the drive's acceleration included, is what says whether a real one would stay standing.
        """
        return self._balance()[0]

    def _balance(self) -> tuple[float, float]:
        """Tipping margin and height of the centre of mass."""
        m, d = self.model, self.data
        roots = {m.body("carrier").id}
        roots |= {m.body(tool_name(b, h)).id for b in BODIES for h in self.belts[b]}
        if self._beam_lifted:
            roots.add(m.body(self.beam).id)
        ids = np.flatnonzero(np.isin(m.body_rootid, list(roots)))
        mass = m.body_mass[ids]
        centre = (mass[:, None] * d.xipos[ids]).sum(axis=0) / mass.sum()
        push = float(d.qacc[m.joint("drive").dofadr[0]])
        point = centre[0] - centre[2] * push / 9.81
        here, line = self.pose("carrier")[0][:2]
        side = WHEEL_Y + WHEEL_HALF_WIDTH
        rear, front = (AXLES_X[0], side), (AXLES_X[1], side)
        if self._stabilizers_down():
            front = (STABILIZER_X, 0.36 + 0.31 + self.leg_reach / SCALE)
        rear, front = (SCALE * np.array(p) for p in (rear, front))
        x, y = point - here, abs(float(centre[1] - line))
        edge = front - rear  # along one flank; the other mirrors it
        flank = (edge[1] * (x - rear[0]) - edge[0] * (y - rear[1])) / np.linalg.norm(edge)
        margin = min(front[0] - x, x - rear[0], flank)
        return float(margin), float(centre[2])

    def _watch_balance(self) -> None:
        self.lowest_balance = min(self.lowest_balance, self.balance())
        if self.lowest_balance < 0.3:
            raise DualBodyError(f"The forklift would tip (margin {self.lowest_balance:.2f} m).")

    def _pawls(self, arms, closed: bool) -> None:
        for arm in arms:
            self.data.ctrl[list(arm.pawls)] = PAWL_TRAVEL * SCALE if closed else 0.0

    def _receipt(self, action: str, subject: str, arm: str, **evidence) -> dict:
        receipt = {
            "time": round(float(self.data.time), 3),
            "action": action,
            "subject": subject,
            "arm": arm,
            "verified": True,
            "evidence": evidence,
        }
        self.receipts.append(receipt)
        return receipt

    # -- belt exchanges ------------------------------------------------------------------

    def _holster(self, arm: Arm, kind: str) -> Holster:
        for holster in self.belts[arm.body]:
            if holster.side == arm.side and holster.tool in kind.split("|"):
                return holster
        raise DualBodyError(f"{arm.id} has no holster for {kind}.")

    def attach(self, kinds: dict[str, str], quarters: dict[str, int] | None = None) -> None:
        """Take tools off the belt: `{arm id: kind}`. All listed arms move together.

        `quarters` fixes how many quarter turns the wrist makes on a tool's square pommel.
        """
        approaches, exits, jobs = [], [], []
        for arm_id, kind in kinds.items():
            arm = self.arms[arm_id]
            if arm.attached:
                raise DualBodyError(f"{arm.id} already carries {arm.attached}.")
            holster = self._holster(arm, kind)
            tool = tool_name(arm.body, holster)
            pos, rot = self.pose(tool)
            allowed = self._dock_contacts(arm, holster, tool)
            up = rot[:, 2]
            seat = pos + up * (ROOF * SCALE + SEAT_GAP)
            _, torso = self.pose(f"{arm.body}_torso")
            out = torso @ np.array([np.cos(holster.outward), np.sin(holster.outward), 0.0])
            stops = [seat + up * APPROACH, seat]
            leave = [seat, seat + up * LIFT_OFF, seat + up * LIFT_OFF + out * SLIDE_OUT]
            options = []
            # The pommel is square, so four wrist headings fit.
            for quarter in [quarters[arm_id]] if quarters else range(4):
                c, s = np.cos(quarter * np.pi / 2), np.sin(quarter * np.pi / 2)
                turn = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.0]])
                options.append((stops + leave[1:], rot @ turn))
            transit, line, _ = self._reach_line(arm, options, allowed)
            split = next(i for i, q in enumerate(line) if self._at(arm, q, seat))
            approaches.append(
                (Move(arm, transit), Move(arm, line[: split + 1], DOCK_SPEED, allowed))
            )
            exits.append(Move(arm, line[split:], DOCK_SPEED, allowed))
            arm.clear_of_belt = line[-1]
            jobs.append((arm, holster, tool))
        self.run([a for a, _ in approaches])
        self.run([b for _, b in approaches])
        allowed = frozenset().union(*(e.allowed for e in exits))
        self._pawls([job[0] for job in jobs], True)
        self.hold(0.5, allowed)
        for arm, _, tool in jobs:
            arm.attached, arm.grip = tool, self._relative(arm, tool)
        self.run(exits)
        self.hold(0.3)
        for arm, holster, tool in jobs:
            self._receipt("attach", tool, arm.id, **self._check_attached(arm, holster))

    def _at(self, arm: Arm, q, pos) -> bool:
        self.plan.qpos[arm.qpos] = q
        mujoco.mj_kinematics(self.plan_model, self.plan)
        return np.linalg.norm(self.flange(arm, self.plan)[0] - pos) < 5e-4 * SCALE

    def _relative(self, arm: Arm, tool: str):
        pos, rot = self.flange(arm)
        tool_pos, tool_rot = self.pose(tool)
        return rot.T @ (tool_pos - pos), rot.T @ tool_rot

    def _check_attached(self, arm: Arm, holster: Holster | None = None) -> dict:
        """Both pawls bear on the pommel, the cap is on the bore roof, the fork is clear."""
        tool = arm.attached
        offset, rot = self._relative(arm, tool)
        gap = abs(float(offset[2]) - ROOF * SCALE)
        lateral = float(np.linalg.norm(offset[:2]))
        tilt = float(np.arccos(np.clip(-rot[2, 2], -1, 1)))
        pawls = [self._touching(f"{arm.prefix}pawl_{k}", tool) for k in "pn"]
        in_fork = holster and self._touching(f"{arm.body}_{holster.name}_holster", tool)
        if not all(pawls) or gap > 0.002 or lateral > 0.004 or tilt > 0.02 or in_fork:
            raise DualBodyError(
                f"{arm.id}: {tool} is not locked on (pawls {pawls}, gap {gap * 1000:.2f} mm, "
                f"offset {lateral * 1000:.2f} mm, tilt {tilt:.3f} rad)."
            )
        return {
            "seat_gap_mm": round(gap * 1000, 3),
            "lateral_mm": round(lateral * 1000, 3),
            "tilt_mrad": round(tilt * 1000, 2),
        }

    def _seat(self, body: str, holster: Holster):
        """Where the holster holds a tool, from the live fork pose."""
        pos, rot = self.pose(f"{body}_{holster.name}_holster")
        return pos + rot[:, 2] * FORK_TOP * SCALE, rot

    def _ways_home(self, arm: Arm, holster: Holster) -> list:
        """Flange stops and headings that slide the carried tool onto its fork from outside."""
        seat, rot = self._seat(arm.body, holster)
        offset, turn = arm.grip
        up, out = rot[:, 2], rot[:, 0]
        options = []
        for sign in (1, -1) if holster.tool == "clamp" else (1,):
            # A clamp hangs equally well turned half way round on its square pommel.
            flange_rot = rot @ np.diag([sign, sign, 1.0]) @ turn.T
            home = seat - flange_rot @ offset + up * 0.0006 * SCALE
            high = home + up * LIFT_OFF
            options.append(([high + out * SLIDE_OUT, high, home], flange_rot))
        return options

    def _correct_line(self, arm: Arm, holster: Holster, allowed) -> tuple[np.ndarray, np.ndarray]:
        """Re-plan the slide onto the fork, and the retreat, from the tool's present seat."""
        self._sync()
        arm.grip = self._relative(arm, arm.attached)
        here, facing = self.flange(arm)
        stops, rot = max(self._ways_home(arm, holster), key=lambda way: np.trace(way[1].T @ facing))
        start = self.data.ctrl[arm.actuators] - arm.trim
        line = self._line(arm, start, [here, *stops], rot, allowed)
        if line is None:
            raise DualBodyError(f"{arm.id}: the corrected path onto the fork is blocked.")
        tool, arm.attached = arm.attached, None
        retreat = [stops[-1], stops[-1] - rot[:, 2] * BACK_OUT]
        empty = self._line(arm, line[-1], retreat, rot, allowed)
        arm.attached = tool
        self._sync()
        if empty is None:
            raise DualBodyError(f"{arm.id}: the corrected retreat from the fork is blocked.")
        return line, empty

    def stow(self, arm_ids) -> None:
        """Hang the attached tools back on their own forks and let go."""
        arrivals, retreats, jobs = [], [], []
        for arm_id in arm_ids:
            arm = self.arms[arm_id]
            if not arm.attached:
                raise DualBodyError(f"{arm.id} has nothing to return.")
            self._check_attached(arm)
            tool = arm.attached
            arm.grip = self._relative(arm, tool)
            holster = next(h for h in self.belts[arm.body] if tool_name(arm.body, h) == tool)
            allowed = self._dock_contacts(arm, holster, tool)
            options = self._ways_home(arm, holster)
            transit, line, empty = self._reach_line(arm, options, allowed, BACK_OUT)
            arrivals.append((Move(arm, transit), Move(arm, line, DOCK_SPEED, allowed)))
            retreats.append(Move(arm, empty, DOCK_SPEED, allowed))
            jobs.append((arm, holster, tool))
        try:
            self.run([a for a, _ in arrivals])
        except ArmsCross:
            if len(jobs) == 1:
                raise
            # Each way home was planned around the other arms as they are now. One at a time, each
            # is planned around where the others have ended up.
            for arm, _, _ in jobs:
                self.stow([arm.id])
                self.ready([arm.id])
            return
        # A hand can slide a couple of millimetres in its bore as the arm turns over, which is
        # enough to catch the fork. Measure it again at the belt and correct the last stretch.
        for i, (arm, holster, _) in enumerate(jobs):
            line, empty = self._correct_line(arm, holster, retreats[i].allowed)
            arrivals[i][1].path, retreats[i].path = line, empty
        self.run([b for _, b in arrivals])
        allowed = frozenset().union(*(r.allowed for r in retreats))
        self._pawls([job[0] for job in jobs], False)
        self.hold(0.5, allowed)
        for job in jobs:
            job[0].attached = job[0].grip = None
        self.run(retreats)
        self.hold(0.4)
        for arm, holster, tool in jobs:
            self._receipt("stow", tool, arm.id, **self._check_stowed(arm.body, holster))

    def _check_stowed(self, body: str, holster: Holster) -> dict:
        """The tool hangs still on its own fork and nothing else touches it."""
        tool = tool_name(body, holster)
        seat, rot = self._seat(body, holster)
        pos, facing = self.pose(tool)
        error = float(np.linalg.norm(pos - seat))
        tilt = float(np.arccos(np.clip(facing[:, 2] @ rot[:, 2], -1, 1)))
        dof = int(self.model.joint(f"free_{tool}").dofadr[0])
        speed = float(np.linalg.norm(self.data.qvel[dof : dof + 3]))
        resting = self._touching(f"{body}_{holster.name}_holster", tool)
        if not resting or error > 0.006 or tilt > 0.03 or speed > 0.015:
            raise DualBodyError(
                f"{tool} is not hanging in its holster (off {error * 1000:.1f} mm, "
                f"tilt {tilt:.3f} rad, {speed:.3f} m/s)."
            )
        return {"error_mm": round(error * 1000, 3), "tilt_mrad": round(tilt * 1000, 2)}

    def belt_ready(self) -> bool:
        try:
            for body in BODIES:
                for holster in self.belts[body]:
                    self._check_stowed(body, holster)
        except DualBodyError:
            return False
        return True

    def ready(self, arm_ids=None) -> None:
        """Bring arms (and whatever they carry) to the open posture in front of the chest."""
        moves = []
        for arm_id in arm_ids or self.arms:
            arm = self.arms[arm_id]
            pos, rot = self._ready_pose(arm)
            goal = self._solve_free(arm, pos, rot)
            path = self._transit(arm, goal)
            if path is None:
                raise DualBodyError(f"{arm.id}: no clear path to the ready posture.")
            moves.append(Move(arm, path))
        self.run(moves)

    def _spin(self, on: bool) -> None:
        for body in BODIES:
            self.data.ctrl[self.model.actuator(f"{body}_driver_motor").id] = 25.0 if on else 0.0

    # -- the shared beam -----------------------------------------------------------------

    def _jaw_travel(self) -> float:
        """How far each jaw closes to sit just off this beam's flange edges."""
        return SCALE * (JAW_OPEN - JAW_SIDE_GAP) - self.job.width_m / 2

    def _jaws(self, closed: bool, arms=None) -> None:
        for arm in arms or self.arms.values():
            for k in "pn":
                servo = self.model.actuator(f"{arm.attached}_jaw_{k}_servo").id
                self.data.ctrl[servo] = self._jaw_travel() if closed else 0.0

    def _jaws_shut(self) -> bool:
        reach = [
            self.data.joint(f"{arm.attached}_jaw_{k}").qpos[0]
            for arm in self.arms.values()
            for k in "pn"
        ]
        return min(reach) > 0.9 * self._jaw_travel()

    def _beam_contacts(self) -> frozenset:
        beam = self.model.body(self.beam).id
        return frozenset(
            frozenset((beam, i))
            for arm in self.arms.values()
            for i in self._tool_bodies(arm.attached)
        )

    def _beam_held(self) -> bool:
        return all(
            self._touching(self.beam, f"{arm.attached}_jaw_{k}")
            for arm in self.arms.values()
            for k in "pn"
        )

    def _grip_beam(self, allowed) -> list[Move]:
        """Set four clamps on the top flange and shut them. Returns the final approach moves."""
        beam_pos, beam_rot = self.pose(self.beam)
        up = beam_rot[:, 2]
        arrive, moves = [], []
        for arm in self.arms.values():
            self._check_attached(arm)
            torso, _ = self.pose(f"{arm.body}_torso")
            sign = 1 if arm.side == "left" else -1
            outer = sign * (torso[1] - self.pose("carrier")[0][1]) > 0
            side = sign * self.job.grips_m[0 if outer else 1]
            along = torso[1] + side - beam_pos[1]
            top = beam_pos + beam_rot @ np.array([0, along, self.job.depth_m / 2])
            seat = top + up * (CLAMP_SEAT * SCALE + 0.002)
            offset, turn = self._relative(arm, arm.attached)
            options = []
            for sign in (1, -1):  # jaws close across the flange
                across = sign * beam_rot[:, 0]
                flange_rot = np.column_stack((np.cross(across, up), across, up)) @ turn.T
                goal = seat - flange_rot @ offset
                options.append(([goal + up * 0.09 * SCALE, goal], flange_rot))
            transit, line, _ = self._reach_line(arm, options, allowed)
            arrive.append(Move(arm, transit))
            moves.append(Move(arm, line, DOCK_SPEED, allowed))
        self.run(arrive)
        self.run(moves)
        self._jaws(True)
        self.hold(0.6, allowed)
        if not self._jaws_shut():
            raise DualBodyError("A clamp did not close under the flange.")
        return moves

    def _stands(self) -> tuple[str, str]:
        """The pair of stands the current beam waits on."""
        lane = self.beam.removeprefix("beam")
        return f"stand_0{lane}", f"stand_1{lane}"

    def _raise_beam(self, height: float, allowed) -> None:
        """Lift the gripped beam and confirm that the clamps alone hold it, level."""
        before = self.pose(self.beam)[0]
        self.carriage(3.0, allowed, lift=self.lift_height() + height)
        after, rot = self.pose(self.beam)
        rise = float(after[2] - before[2])
        roll = float(np.arcsin(np.clip(rot[2, 1], -1, 1)))
        on_stand = any(self._touching(self.beam, stand) for stand in self._stands())
        if not self._beam_held() or on_stand or abs(rise - height) > 0.03 or abs(roll) > 0.02:
            raise DualBodyError(
                f"The beam lift failed (rose {rise:.3f} m, tilt {roll:.3f} rad, "
                f"all jaws bearing: {self._beam_held()})."
            )
        load = {
            arm.id: round(float(np.abs(self._torque_use(arm)).max()), 2)
            for arm in self.arms.values()
        }
        self._receipt(
            "lift",
            self.beam,
            "all",
            beam_kg=round(float(self.model.body(self.beam).mass[0]), 1),
            rise_mm=round(rise * 1000, 1),
            end_to_end_tilt_mrad=round(roll * 1000, 2),
            peak_joint_torque_share=load,
        )
        self._beam_lifted = True

    def _release_beam(self, moves: list[Move], allowed) -> None:
        self._beam_lifted = False
        self._jaws(False)
        self.hold(0.6, allowed)
        self.run([Move(v.arm, v.path[::-1], DOCK_SPEED, allowed) for v in moves])
        self.hold(0.4)

    def carry_beam(self, height: float = 0.5) -> None:
        """Four clamps take the I-beam, the boom raises it, and it goes back down."""
        allowed = self._beam_contacts()
        moves = self._grip_beam(allowed)
        before = self.pose(self.beam)[0]
        self._raise_beam(height, allowed)
        self.stage = "The forklift drives with the beam in its hands"
        self.stabilizers(False, allowed)
        self.drive(CARRY_BACK, allowed)
        if not self._beam_held():
            raise DualBodyError("A clamp lost the beam while driving.")
        self.drive(0.0, allowed)
        self.stabilizers(True, allowed)
        self.stage = "The beam goes back on its stands"
        self.carriage(3.0, allowed, lift=0.0)
        self._release_beam(moves, allowed)
        final, _ = self.pose(self.beam)
        shift = float(np.linalg.norm(final - before))
        if shift > 0.02 or not all(self._touching(self.beam, s) for s in self._stands()):
            raise DualBodyError(f"The beam did not settle on its stands (moved {shift:.3f} m).")
        self._receipt("lower", self.beam, "all", shift_mm=round(shift * 1000, 2))

    def set_roof_beam(self, seat: int) -> None:
        """Pick up the roof beam, raise it outside the bay, drive in over the rafters, set it."""
        distance, seat_z = SEATS_M[seat]
        allowed = self._beam_contacts()
        self.carriage(1.5, lift=ROOF_PICK_LIFT)
        moves = self._grip_beam(allowed)
        self._raise_beam(0.3, allowed)
        self.stage = "The boom lifts the roof beam above the rafters"
        underside = self.pose(self.beam)[0][2] - self.job.depth_m / 2
        height = self.lift_height() + seat_z + ROOF_CLEARANCE - underside
        self.carriage(12.0, allowed, lift=height)
        self.stage = "It drives in with the boom up"
        self.stabilizers(False, allowed)
        here = float(self.data.joint("drive").qpos[0])
        target = CENTRELINE_X_M - distance
        self.drive(here + target - ROOF_REACH - self.pose(self.beam)[0][0], allowed)
        if not self._beam_held():
            raise DualBodyError("A clamp lost the beam while driving.")
        self.stabilizers(True, allowed)
        self.stage = "The boom reaches out over the seats"
        self.carriage(6.0, allowed, reach=ROOF_REACH)
        # The levelled girder sags a few millimetres under load; take that out of the reach.
        miss = target - float(self.pose(self.beam)[0][0])
        self.carriage(1.0, allowed, reach=ROOF_REACH + miss)
        loaded = self._balance()
        self.stage = f"The beam goes down on its seats, {seat_z:.2f} m up"
        if self.manual:
            from .dexterity import register

            register(self, allowed)
        gap = self.pose(self.beam)[0][2] - self.job.depth_m / 2 - seat_z
        # 5 mm past contact takes the weight off the jaw toes.
        self.carriage(3.0, allowed, lift=self.lift_height() - gap - 0.005)
        if self.erect:
            from .erect import fasten

            fasten(self, seat, allowed)
        if self.manual:
            from .dexterity import install

            install(self, allowed)
            moves = [v for v in moves if v.arm.id not in ("a_left", "b_right")]
        self._release_beam(moves, allowed)
        self.carriage(1.5, lift=self.lift_height() + 0.3)
        pos, rot = self.pose(self.beam)
        on_seats = all(self._touching(self.beam, f"frame_{i}") for i in range(2))
        off = pos - np.array([target, 0, seat_z + self.job.depth_m / 2])
        yaw = float(np.arctan2(-rot[0, 1], rot[1, 1]))
        dof = int(self.model.joint("free_" + self.beam).dofadr[0])
        still = np.linalg.norm(self.data.qvel[dof : dof + 6]) < 0.01
        if not on_seats or not still or abs(off[0]) > 0.02 or abs(off[2]) > 0.01:
            raise DualBodyError(f"The roof beam is not resting on its seats (off {off.round(3)}).")
        self._receipt(
            "set_roof_beam",
            self.beam,
            "all",
            beam_kg=round(float(self.model.body(self.beam).mass[0]), 1),
            seat_height_m=seat_z,
            from_centreline_m=distance,
            across_error_mm=round(float(off[0]) * 1000, 1),
            along_error_mm=round(float(off[1]) * 1000, 1),
            skew_mrad=round(yaw * 1000, 1),
            reached_out_m=ROOF_REACH,
            tipping_margin_m=round(loaded[0], 2),
            slope_to_tip_deg=round(float(np.degrees(np.arctan2(*loaded))), 1),
        )
        self.stage = "It backs out and lowers the boom"
        self.carriage(6.0, reach=0.0)
        self.stabilizers(False)
        self.drive(0.0)
        self.stabilizers(True)
        self.carriage(12.0, lift=0.60 if (self.bay and seat) or self.manual else 0.0)

    def _torque_use(self, arm: Arm) -> np.ndarray:
        """Each joint's servo torque as a share of its limit."""
        limit = self.model.actuator_forcerange[arm.actuators, 1]
        return self.data.actuator_force[arm.actuators] / limit

    # -- the demonstration ---------------------------------------------------------------

    def demonstrate(self) -> None:
        """Hands on, shared lift, hands back, second tools on, twist, everything back."""
        self.stage = "A reach forklift brings both bodies to the work"
        self.drive(0.0)
        self.stabilizers(True)
        self.stage = "Each body takes two hands from its belt"
        self.attach({arm: "clamp" for arm in self.arms})
        self.stage = "Four hands and one boom raise a 224 kg I-beam"
        self.carry_beam()
        self.stage = "Hands go back on the belts"
        self.ready()
        self.stow(self.arms)
        self.ready()
        self.stage = "Same wrists, second tools: driver and hook"
        self.attach({arm: "driver|hook" for arm in self.arms})
        self.ready()
        self.stage = "Drivers run while both waists turn"
        self._spin(True)
        self.carriage(1.8, a_waist=0.35, b_waist=-0.35)
        speeds = [float(self.data.joint(f"{b}_driver_spin").qvel[0]) for b in BODIES]
        for arm in self.arms.values():
            evidence = self._check_attached(arm)
            self._receipt("carry_through_twist", arm.attached, arm.id, **evidence)
        if min(speeds) < 10:
            raise DualBodyError(f"A driver is not turning ({speeds} rad/s).")
        self.stage = "Every tool returns to its own holster"
        self._spin(False)
        self.carriage(1.8, a_waist=0.0, b_waist=0.0)
        self.stow(self.arms)
        self.ready()
        self.hold(1.0)
        if not self.belt_ready():
            raise DualBodyError("A belt tool moved after it was returned.")

    def demonstrate_roof(self, seat: int = 3) -> None:
        """Hands on, one roof beam set at its real height, hands back."""
        if (self.erect or self.manual) and seat != 0:
            raise DualBodyError("Hardware is staged only at the eave")
        self.stage = "The forklift drives up to a roof beam"
        self.drive(0.0)
        self.stabilizers(True)
        self.stage = "Each body takes two hands from its belt"
        self.attach({arm: "clamp" for arm in self.arms})
        self.stage = f"Four hands take a {self.model.body(self.beam).mass[0]:.0f} kg roof beam"
        self.set_roof_beam(seat)
        self.stage = "Hands go back on the belts"
        self.ready()
        self.stow(self.arms)
        self.ready()
        self.hold(0.5)
        if not self.belt_ready():
            raise DualBodyError("A belt tool moved after it was returned.")

        if self.erect:
            from .erect import verify

            verify(self)
        if self.manual:
            from .dexterity import verify_bolts

            verify_bolts(self)

    def _check_bay(self, count: int) -> list[dict]:
        """Inspect all delivered members again, including previously released ones."""
        results = []
        for i in range(count):
            name = f"beam_{i}" if i else "beam"
            distance, z = SEATS_M[-i - 1]
            pos, rot = self.pose(name)
            err = pos - np.array([CENTRELINE_X_M - distance, 0, z + self.job.depth_m / 2])
            yaw = float(np.arctan2(-rot[0, 1], rot[1, 1]))
            speed = np.linalg.norm(self.data.joint("free_" + name).qvel)
            beam = self.model.body(name).id
            contacts = set()
            for contact in self.data.contact[: self.data.ncon]:
                pair = set(self.model.geom_bodyid[contact.geom])
                if beam in pair:
                    contacts.update(pair - {beam})
            seats = {self.model.body(f"frame_{j}").id for j in range(2)}
            if (
                contacts != seats
                or speed >= 0.01
                or abs(yaw) > 0.016
                or rot[2, 2] < 0.9998
                or np.any(np.abs(err) > [0.020, 0.005, 0.010])
            ):
                raise DualBodyError(
                    f"{name} failed roof check: offset {err}, skew {yaw}, "
                    f"speed {speed}, contacts {contacts}"
                )
            results.append(
                dict(
                    beam=name,
                    seat_m=z,
                    offset_mm=(err * 1000).round(3).tolist(),
                    skew_mrad=round(1000 * yaw, 3),
                )
            )
        return results

    def _feed(self, index: int):
        """Bring the next loaded stands into the pickup lane, then centre to measurement."""
        self.stage = "The shuttle indexes the next beam"
        if index:
            self.carriage(9.0, feed=BAY_PITCH * index)
        self.hold(0.4)
        offset = float(self.pose(self.beam)[0][1])
        if abs(offset) > 0.05:
            raise DualBodyError("Shuttle missed its pickup lane")
        self.carriage(1.5, feed=BAY_PITCH * index + offset)
        self.hold(0.4)
        residual = float(self.pose(self.beam)[0][1])
        supported = all(self._touching(self.beam, stand) for stand in self._stands())
        if abs(residual) > 0.002 or not supported:
            raise DualBodyError(f"{self.beam} not centred and supported: {residual}")
        self._receipt(
            "feed",
            self.beam,
            "shuttle",
            initial_mm=round(offset * 1000, 3),
            residual_mm=round(residual * 1000, 3),
        )

    def demonstrate_bay(self):
        """One uninterrupted ridge-to-eave run with four distinct free beams."""
        if not self.bay:
            raise DualBodyError("Requires bay scene")
        self.stage = "The forklift drives up to the rack"
        self.drive(0.0)
        self.stabilizers(True)
        self.stage = "Each body takes two hands from its belt"
        self.attach({arm: "clamp" for arm in self.arms})
        for index in range(len(SEATS_M)):
            self.beam = f"beam_{index}" if index else "beam"
            self._feed(index)
            self.stage = "Four hands take a roof beam"
            self.set_roof_beam(len(SEATS_M) - 1 - index)
            self._check_bay(index + 1)
        self.stage = "Hands go back on the belts"
        self.ready()
        self.stow(self.arms)
        self.ready()
        self.hold(1.0)
        if not self.belt_ready():
            raise DualBodyError("Unseated tool")
        self._receipt("bay", "roof", "all", members=self._check_bay(len(SEATS_M)))
