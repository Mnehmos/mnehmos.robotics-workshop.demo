"""The dual-body robot braces the left wall: two hooks hang each rod, two drivers tighten both.

The crane lays a rod level on the beam stands. The robot takes it with one hook of each body, under
two spools made for them. Both arms turn it to the slope of the wall together, the forklift takes
it to the columns, and it goes over the lips of their brackets and drops in. Its weight keeps it
there, so the hooks can leave. The outer hands then turn the two take-ups with the same drivers
that ran in the roof bolts.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from .brace_rods import (
    LEAD,
    LOWER_PLAY,
    ROBOT_RODS,
    SPOOL_AT,
    SPOOL_CORE,
    UPPER_PLAY,
    WORM_DRAG,
    WORM_EFFICIENCY,
    lean,
)
from .dual_body import NOSE_TRAVEL, SCALE, TOOL_MOUNT
from .dual_body_control import CLEARANCE, DOCK_SPEED, DualBodyError, Move
from .erection_control import ROD_TENSION
from .first_bay import HEAD_HEIGHT, JOINT_RESERVE, PARK, ROBOT_X, SPIN, SiteRobot

HOOK_SEAT = SCALE * np.array([0.0215, 0.0, -(TOOL_MOUNT + 0.139)])  # floor of the hook, tool frame
HOOKS = {"a_right": SPOOL_AT, "b_left": -SPOOL_AT}  # hand: spool, along the rod
WRISTS = {"a_right": 1, "b_left": 3}  # headings that can follow a rod all the way round
DRIVERS = {1: "a_left", -1: "b_right"}  # by which way the rod climbs
UNDER = 0.050  # m; how far below a spool the hook's lip passes
PICK_AHEAD = 1.10  # m from the torsos to a rod in the hooks
REACH = 0.42  # m of boom kept in hand, to come in to the wall and back off again
STAND_OFF = 0.25  # m from the wall when the forklift stops
HOIST = 0.46  # m the hands raise a rod as they turn it, so its low end stays in reach
TIGHTEN_LIFT, TIGHTEN_REACH = 0.48, 0.34  # m; puts both take-ups where the drivers can face them
OVER_LIP = 0.042  # m a rod rides above its seat to clear the lip
LEFT_WALL_DONE = "left wall braced"  # signal to the crane
SEAT_OFF = 0.022  # m a seated rod may sit from centre; it slides down onto its upper head
CREEP = 4.0  # rad/s asked of a driver once its rod pulls; the load slows it further
PUSH_ROOM = 0.004  # m a hung rod can be pushed back in its brackets
IDLE = SCALE * np.array([0.24, 0.42, 0.50])  # where the outer hands wait, clear of the columns


def turn_x(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


class RodRobot(SiteRobot):
    """Adds the bracing job to the robot that has just finished the roof."""

    def __init__(self, *args):
        super().__init__(*args)
        self.take_ups: dict[str, float] = {}  # rods being tightened, with their starting length

    # Physics of the take-up ----------------------------------------------------------------

    def _advance(self):
        """A take-up draws its rod in as it turns, and gets harder to turn as the rod pulls."""
        for name, natural in self.take_ups.items():
            turns = abs(float(self.data.joint(f"{name}_turn").qpos[0])) / (2 * math.pi)
            tendon = self.crane.tendon[name]
            self.model.tendon_lengthspring[tendon, 1] = natural - LEAD * turns
            drag = self.crane.rod_tension(name) * LEAD / (2 * math.pi * WORM_EFFICIENCY)
            dof = self.model.joint(f"{name}_turn").dofadr[0]
            self.model.dof_frictionloss[dof] = WORM_DRAG + drag
        super()._advance()

    # Hooks ---------------------------------------------------------------------------------

    def _on_hooks(self, rod):
        ids = [self.model.body(rod).id]
        return frozenset(
            frozenset((i, tool))
            for arm in HOOKS
            for tool in self._tool_bodies(self.arms[arm].attached)
            for i in ids
        )

    def _on_stands(self, rod):
        return any(self._touching(rod, f"stand_{i}") for i in range(2))

    def _carried(self, rod):
        return all(self._touching(rod, self.arms[arm].attached) for arm in HOOKS)

    def _swing_path(self, arms, rod, turn, shift, allowed, starts=None, yaw=0.0):
        """Joint paths that turn a hooked rod about its middle and shift it, all hands in step.

        The turn is about the world's X axis and the yaw about its Z axis.
        None if a hand cannot follow, or anything would touch.
        """
        centre, facing = self.pose(rod)
        begin = {a.id: self.data.ctrl[a.actuators] - a.trim for a in arms} | (starts or {})
        self._sync()
        hands = {}
        for arm in arms:
            self.plan.qpos[arm.qpos] = begin[arm.id]
            mujoco.mj_kinematics(self.plan_model, self.plan)
            hands[arm.id] = self.flange(arm, self.plan)
        count = max(2, math.ceil(abs(turn) / 0.02), math.ceil(np.linalg.norm(shift) / 0.01))
        paths = {a.id: [np.asarray(begin[a.id])] for a in arms}
        adr, quat = self._free(rod), np.zeros(4)
        for k in range(1, count + 1):
            c, s = math.cos(yaw * k / count), math.sin(yaw * k / count)
            around = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
            spin = around @ turn_x(turn * k / count)
            move = np.asarray(shift) * k / count
            mujoco.mju_mat2Quat(quat, (spin @ facing).ravel())
            self.plan.qpos[adr : adr + 3] = centre + move
            self.plan.qpos[adr + 3 : adr + 7] = quat
            for arm in arms:
                here, hand = hands[arm.id]
                goal = centre + spin @ (here - centre) + move
                q = self._ik(arm, goal, spin @ hand, paths[arm.id][-1], 40)
                if q is None or np.abs(q - paths[arm.id][-1]).max() > 0.2:
                    return None
                paths[arm.id].append(q)
            poses = [(a, paths[a.id][-1]) for a in arms]
            if self._blocked(poses, 0.0, allowed):
                return None
        return {i: np.array(p) for i, p in paths.items()}

    def _swing(self, rod, turn, shift, allowed, speed=0.4, yaw=0.0):
        arms = [self.arms[i] for i in HOOKS]
        paths = self._swing_path(arms, rod, turn, shift, allowed, yaw=yaw)
        if paths is None:
            raise DualBodyError(f"{rod}: the two hooks cannot turn it together.")
        steps = np.max([np.abs(np.diff(p, axis=0)).max(axis=1) for p in paths.values()], axis=0)
        clock = np.concatenate(([0.0], np.cumsum(steps)))
        self._drive([Move(a, paths[a.id], speed, allowed, clock) for a in arms])

    def _plan_hook(self, arm, rod, allowed):
        """A way in under a spool whose posture can also turn the rod to its slope."""
        at, facing = self.pose(rod)
        self._check_attached(arm)
        offset, turn = arm.grip = self._relative(arm, arm.attached)
        flange = facing @ turn.T
        seat = at + facing @ np.array([0, HOOKS[arm.id], -SPOOL_CORE - 0.002])
        goal = seat - facing @ HOOK_SEAT - flange @ offset
        below = goal - [0, 0, UNDER]
        stops = [below - [0.25, 0, 0], below, goal]
        full = arm.limits
        arm.limits = full + [JOINT_RESERVE, -JOINT_RESERVE]
        try:
            for _ in range(4):
                self._sync()
                for q in self._candidates(arm, stops[0], flange, 14):
                    if self._blocked([(arm, q)], CLEARANCE, allowed):
                        continue
                    line = self._line(arm, q, stops, flange, allowed)
                    if line is None:
                        continue
                    follows = self._swing_path(
                        [arm], rod, lean(rod), [0, 0, HOIST], allowed, {arm.id: line[-1]}
                    )
                    self._sync()
                    if not follows:
                        continue
                    transit = self._transit(arm, q)
                    if transit is not None:
                        return Move(arm, transit), Move(arm, line, DOCK_SPEED, allowed)
        finally:
            arm.limits = full
        raise DualBodyError(f"{arm.id}: no way under {rod}.")

    def _idle(self, ids):
        """Fold hands back beside the chest, out of the way of the columns."""
        moves = []
        for i in ids:
            arm = self.arms[i]
            at, facing = self.pose(f"{arm.body}_torso")
            sign = 1 if arm.side == "left" else -1
            goal = self._solve_free(
                arm, at + facing @ (IDLE * [1, sign, 1]), facing @ np.diag([1.0, -1.0, -1.0])
            )
            path = self._transit(arm, goal)
            if path is None:
                raise DualBodyError(f"{i}: no clear path out of the way.")
            moves.append(Move(arm, path))
        self.run(moves)

    def take_rod(self, rod):
        """Hook a rod off the stands, lift it, and turn it to the slope of the wall."""
        x = self.pose(rod)[0][0]
        self.drive(x - PICK_AHEAD - ROBOT_X)
        allowed = self._on_hooks(rod)
        plans = [self._plan_hook(self.arms[i], rod, allowed) for i in HOOKS]
        self.run([a for a, _ in plans])
        self.run([b for _, b in plans])
        before = self.pose(rod)[0]
        self.carriage(2.0, allowed, lift=self.lift_height() + 0.30)
        rise = float((self.pose(rod)[0] - before)[2])
        if not self._carried(rod) or abs(rise - 0.30) > 0.03 or self._on_stands(rod):
            raise DualBodyError(f"{rod} did not come up on the hooks (rose {rise:.3f} m).")
        self._receipt("lift_rod", rod, "a_right+b_left", rise_mm=round(rise * 1000, 1),
                      rod_kg=round(float(self.model.body(rod).subtreemass[0]), 1))  # fmt: skip
        self.load, self.load_rests = rod, frozenset()
        self.carriage(2.0, allowed, reach=REACH)
        self._swing(rod, lean(rod), [0, 0, HOIST], allowed)
        return allowed

    def _target(self, rod):
        """Where the rod belongs, measured from the live brackets: its middle and its slope."""
        a, b = self.crane.rod_ends(rod)
        along = b - a
        return (a + b) / 2, math.atan2(along[2], along[1])

    def _off(self, rod):
        """How far a held rod is from its seat, and how much its slope is out."""
        goal, slope = self._target(rod)
        at, facing = self.pose(rod)
        along = facing[:, 1]
        return goal - at, slope - math.atan2(along[2], along[1])

    def _askew(self, rod):
        """How far a held rod must yaw to lie along the wall, one end no nearer than the other."""
        a, b = self.crane.rod_ends(rod)
        wall, bar = b - a, self.pose(rod)[1][:, 1]
        return float(bar[0] / bar[1] - wall[0] / wall[1])

    def hang_rod(self, rod, allowed):
        """Bring a hooked rod to the wall, over the bracket lips, and let its weight seat it."""
        off, _ = self._off(rod)
        here = float(self.data.joint("drive").qpos[0])
        self.drive(here + off[0] - STAND_OFF, allowed)
        self.stabilizers(True, allowed)
        off, _ = self._off(rod)
        self.carriage(3.0, allowed, lift=self.lift_height() + off[2] + OVER_LIP)
        for stage in range(9):
            off, slope = self._off(rod)
            off = off + [-0.10 if stage < 2 else 0.0, 0, OVER_LIP]
            askew = self._askew(rod)
            if stage > 2 and np.abs(off).max() < 0.0015 and max(abs(slope), abs(askew)) < 0.0004:
                break
            if abs(off[0]) > 0.001:
                self.carriage(1.5, allowed, reach=float(self._forks[0]) + off[0])
                askew = self._askew(rod)
            self._swing(rod, slope, [0, off[1], off[2]], allowed, 0.1, yaw=askew)
        self.load_rests = frozenset(self.crane.rods[rod].parts)  # it lands in their brackets
        self.carriage(3.0, allowed, lift=self.lift_height() - OVER_LIP - 0.004)
        self.hold(0.3, allowed)
        # The hooks leave square to the rod and centred in the spools, so nothing catches. As they
        # let go the rod slides down a little, until its upper head bears on its bracket.
        for drop in (0.004, 0.003, 0.003, UNDER):
            axes = self.pose(rod)[1]
            aside = -self._hook_offset(rod) * axes[:, 1]
            self._swing(rod, 0.0, aside - drop * axes[:, 2], allowed, 0.1)
            self.hold(0.3, allowed)
        if self._carried(rod) or not self.seated(rod):
            off, slope = self._off(rod)
            raise DualBodyError(
                f"{rod} is not in its brackets (off {np.round(off * 1000, 1)} mm, {slope:.4f} rad, "
                f"still on a hook: {self._carried(rod)})."
            )
        self.load = None
        self.carriage(2.5, reach=0.0)
        self.hold(0.3)
        off, _ = self._off(rod)
        self._receipt(
            "hang_rod",
            rod,
            "a_right+b_left",
            off_seat_mm=round(float(np.linalg.norm(off)) * 1000, 2),
            roll_deg=round(math.degrees(self.roll(rod)), 2),
        )

    def _hook_offset(self, rod):
        """How far the hooks sit from the middle of their spools, along the rod."""
        at, axes = self.pose(rod)
        off = []
        for i, spool in HOOKS.items():
            tool, facing = self.pose(self.arms[i].attached)
            off.append(axes[:, 1] @ (tool + facing @ HOOK_SEAT - at) - spool)
        return float(np.mean(off))

    def roll(self, rod):
        """How far a rod has turned about its own length, in radians."""
        return math.acos(min(1.0, float(self.pose(rod)[1][0, 0])))

    def seated(self, rod):
        """Both ends rest in their brackets, with the rod the right way up."""
        off, slope = self._off(rod)
        ends = [self._touching(rod, part) for part in self.crane.rods[rod].parts]
        upright = self.roll(rod) < 0.06
        return all(ends) and upright and np.linalg.norm(off) < SEAT_OFF and abs(slope) < 0.005

    # Drivers ---------------------------------------------------------------------------------

    def _nose_through(self, arm):
        nose = self.model.body(f"{arm.body}_driver_nose").id
        rods = {self.model.body(n).id for n in ROBOT_RODS}
        near = [i for i in range(self.model.nbody) if self.model.body_rootid[i] in rods]
        return super()._nose_through(arm) | {frozenset((nose, i)) for i in near}

    def _face(self, arms, worms):
        """Bring each driver level in front of its take-up, socket 20 cm off."""
        moves = []
        for rod, arm in arms.items():
            head, facing = self.pose(worms[rod])
            tool, axes = self.pose(arm.attached)
            reach = axes.T @ (self._tip(arm) - tool)
            offset, turn = arm.grip = self._relative(arm, arm.attached)
            options = []
            for heading in np.arange(8) * math.pi / 4:
                c, s = math.cos(heading), math.sin(heading)
                want = facing @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
                flange = want @ turn.T
                tip = head + facing[:, 2] * 0.03 - want @ reach - flange @ offset
                stops = [tip + facing[:, 2] * d for d in (0.17, 0.15, -0.045)]
                options.append((stops, flange))
            transit, _, _ = self._reach_line(arm, options, self._nose_through(arm))
            moves.append(Move(arm, transit))
        self.run(moves)

    def tighten_pair(self, rods):
        """Two drivers turn both take-ups together until each rod pulls its share."""
        arms = {rod: self.arms[DRIVERS[1 if lean(rod) > 0 else -1]] for rod in rods}
        worms = {rod: f"{rod}_worm" for rod in rods}
        self._face(arms, worms)
        self._match_flats(arms, worms)
        self._aim(arms, worms)
        contacts = {
            frozenset((self.model.body(worms[rod]).id, i))
            for rod, arm in arms.items()
            for i in self._tool_bodies(arm.attached)
        }
        axis = {rod: self.pose(worms[rod])[1][:, 2] for rod in rods}

        def gap(rod):
            head, facing = self.pose(worms[rod])
            return float(facing[:, 2] @ (self._tip(arms[rod]) - head)) - HEAD_HEIGHT

        self._drive([self._slide(a, -axis[r] * (gap(r) - 0.016), 0.3) for r, a in arms.items()])
        for tries in range(1, 5):
            aim = self._aim(arms, worms)
            self.holding |= frozenset(contacts)
            press = 0.016 + 0.25 * NOSE_TRAVEL * SCALE + PUSH_ROOM
            self._drive([self._slide(a, -axis[r] * press, 0.06) for r, a in arms.items()])
            if all(gap(rod) < 0.002 for rod in rods):
                break
            self._drive([self._slide(a, axis[r] * press, 0.1) for r, a in arms.items()])
            self.holding -= contacts
            self._match_flats(arms, worms)
        else:
            raise DualBodyError("A socket would not go onto its take-up.")
        off = self.crane._check_panel(rods, paths=False)
        before = {n: self.crane.pose(n)[0] for n in self.crane.steel}
        for rod in rods:
            self.take_ups[rod] = self.crane._drawn(rod) + UPPER_PLAY + LOWER_PLAY
            self.crane.fit_rod(rod, self.take_ups[rod])
        motor = {r: self.model.actuator(f"{a.body}_driver_motor").id for r, a in arms.items()}
        torque = dict.fromkeys(rods, 0.0)

        def tight():
            for rod in rods:
                pull = self.crane.rod_tension(rod)
                speed = 0.0 if pull >= ROD_TENSION else SPIN if pull == 0 else CREEP
                self.data.ctrl[motor[rod]] = -speed
                if speed:
                    torque[rod] = abs(float(self.data.actuator_force[motor[rod]]))
            return all(self.crane.rod_tension(rod) >= ROD_TENSION for rod in rods)

        self.beam = rods[0]
        self._until(tight, 18.0, "a rod did not come tight")
        self._spin_drivers(0.0)
        self.hold(0.5)
        self.crane.accept_rods(rods, off, before)
        for rod, arm in arms.items():
            self._receipt(
                "tighten_rod",
                rod,
                arm.id,
                turns=round(abs(float(self.data.joint(f"{rod}_turn").qpos[0])) / 2 / math.pi, 2),
                torque_nm=round(torque[rod], 1),
                tension_kn=round(self.crane.rod_tension(rod) / 1000, 2),
                socket_aim_mm=round(aim * 1000, 2),
                tries=tries,
            )
        self._drive([self._slide(a, axis[r] * 0.22) for r, a in arms.items()])
        self.holding -= contacts
        self.hold(0.3)

    # The job ---------------------------------------------------------------------------------

    def brace_left_wall(self):
        crane = self.crane
        crane.event("Robot takes its two hooks from its belts")
        self.attach(dict.fromkeys(HOOKS, "hook"), WRISTS)
        for number, rod in zip(("first", "second"), ROBOT_RODS):
            self.ready(list(HOOKS))
            self._idle([i for i in self.arms if i not in HOOKS])
            if rod == ROBOT_RODS[0]:
                crane.event("Robot waits for the first left wall rod")
            self.wait_for(f"fed {rod}")
            crane.event(f"Robot picks up the {number} left wall rod")
            allowed = self.take_rod(rod)
            crane.event(f"Robot hangs the {number} left wall rod")
            self.hang_rod(rod, allowed)
            if rod != ROBOT_RODS[-1]:
                crane.event("Robot returns for the second left wall rod")
                self.carriage(1.5, lift=0.4)
                self.stabilizers(False)
                self.drive(PARK)
                self.lockstep.signal(f"parked {rod}")
                self.carriage(2.0, lift=0.0)
        crane.event("Robot swaps its hooks for drivers")
        self.ready(list(HOOKS))
        self.stow(list(HOOKS))
        self.attach(dict.fromkeys(DRIVERS.values(), "driver"))
        crane.event("Robot tightens the rods in the left wall")
        self.carriage(2.5, lift=TIGHTEN_LIFT, reach=TIGHTEN_REACH)
        self.tighten_pair(list(ROBOT_RODS))
        crane.event("Robot hangs its tools back on its belts")
        self.ready()
        self.stow(list(DRIVERS.values()))
        self.stabilizers(False)
        self.drive(PARK)
        self.ready()
        if not self.belt_ready():
            raise DualBodyError("A belt tool moved after it was returned.")
        self.lockstep.signal(LEFT_WALL_DONE)
