"""The first bay with two machines at work: the crane and the dual-body robot on its forklift.

The crane sets the heavy frames alone. Then it feeds roof beams onto two stands outside the
left eave. The robot takes each one in four hands, drives in over the rafters, lines the bolt
holes up, and sets it. Its inner hands hold the beam while its outer hands swap clamps for
drivers and run the four bolts in. Meanwhile the crane sets the matching beam on the right half.

Each machine is driven by its own thread, and the two advance the shared physics in lockstep.
"""

from __future__ import annotations

import math
import threading
from dataclasses import replace

import mujoco
import numpy as np

from .dual_body import (
    BODIES,
    BOLTING_BELTS,
    JOBS,
    NOSE_TRAVEL,
    SCALE,
    build_dual_body,
    tool_name,
)
from .dual_body_control import (
    DOCK_SPEED,
    READY,
    ROOF_CLEARANCE,
    ROOF_PICK_LIFT,
    ROOF_REACH,
    TUCKED,
    DualBodyError,
    DualBodyRobot,
    Move,
)
from .erection import BAY, IN, PEDESTAL, build_erection
from .erection_control import ErectionError, Erector, label

FEED_X = -10.5  # beam stands, on the building's X axis
ROBOT_X = FEED_X - JOBS["roof"].beam_x_m  # the forklift's working position
EAVE_REACH = 2.0  # shorter at the eave, so the stabilizers come down clear of the beam stands
PARK = -4.0  # forklift travel behind its working position while the crane feeds it
FEED_SWING, FEED_REACH = math.radians(-74), 13.2  # way round the outside of the left column
# The outer hands grip close to the coped beam ends, mostly on the full top flange.
ROOF_JOB = replace(JOBS["roof"], grips_m=(0.20, 0.70))
BEAM_DEPTH = ROOF_JOB.depth_m

# Roof bolts: 3/4 in, ten threads to the inch, waiting part way out of the beam's lower flange.
THREAD = 0.1 * IN
TURNS = 6
HEAD_FLATS, HEAD_HEIGHT = 1.25 * IN, 0.0119
THREAD_DRAG = 3.0  # Nm; keeps a loose bolt from turning until the socket has hold of it
FLANGE = 0.205 * IN
SPIN = 16.0  # rad/s at the driver
JOINT_RESERVE = 0.12  # rad kept free at each joint stop when choosing a posture
TIGHT_NM = 45.0  # least torque that counts as tight; the driver stalls near 60
DROP_STANDINS = ("beam", "frame_0", "frame_1", "scale_figure")


def _screws(site: mujoco.MjSpec, beam: str) -> None:
    """Give a beam four captive bolts that only turning can drive down.

    Each head is a real hexagon for the socket to grip. The thread is a coupling between turning
    and travel, and the bolt goes tight at the end of its travel.
    """
    body = site.body(beam)
    for geom in list(body.geoms):
        if geom.name.startswith("bolt_"):
            site.delete(geom)
    for end, y in (("a", -90 * IN), ("b", 90 * IN)):
        for k, x in enumerate((-1.25 * IN, 1.25 * IN)):
            name = f"screw_{beam}_{end}{k}"
            screw = body.add_body(name=name, pos=[x, y, FLANGE + TURNS * THREAD])
            screw.add_joint(
                name=f"{name}_feed", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1], armature=2.0
            )
            screw.add_joint(
                name=f"{name}_turn",
                type=mujoco.mjtJoint.mjJNT_HINGE,
                axis=[0, 0, 1],
                limited=mujoco.mjtLimited.mjLIMITED_TRUE,
                range=[-math.degrees(2 * math.pi * TURNS) if site.compiler.degree
                       else -2 * math.pi * TURNS, 0.0],
                armature=0.002,
                frictionloss=THREAD_DRAG,
                solref_limit=[0.004, 1.0],
                solref_friction=[0.004, 1.0],
                solimp_friction=[0.98, 0.999, 0.001, 0.5, 2],
            )  # fmt: skip
            screw.add_geom(
                type=mujoco.mjtGeom.mjGEOM_MESH,
                meshname="hex_head",
                contype=8,
                conaffinity=8,
                friction=[0.2, 0.005, 0.0005],
                solref=[0.004, 1.0],
                mass=0.12,
                rgba=[0.95, 0.78, 0.2, 1],
            )
            screw.add_geom(
                type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                fromto=[0, 0, 0, 0, 0, -0.05],
                size=[0.0095, 0, 0],
                contype=0,
                conaffinity=0,
                mass=0.11,
                rgba=[0.85, 0.70, 0.2, 1],
            )
            thread = site.add_equality(
                name=f"{name}_thread",
                type=mujoco.mjtEq.mjEQ_JOINT,
                objtype=mujoco.mjtObj.mjOBJ_JOINT,
                name1=f"{name}_feed",
                name2=f"{name}_turn",
            )
            thread.solref = [0.004, 1.0]
            thread.solimp[:3] = [0.98, 0.999, 0.0005]
            thread.data[:5] = [0, THREAD / (2 * math.pi), 0, 0, 0]


def build_first_bay() -> mujoco.MjSpec:
    """The erection site with the robot, its forklift, and its two beam stands added."""
    site = mujoco.MjSpec.from_string(build_erection()[0])
    corner = HEAD_FLATS / math.sqrt(3)
    site.add_mesh(
        name="hex_head",
        uservert=[
            v
            for z in (0.0, HEAD_HEIGHT)
            for i in range(6)
            for v in (
                corner * math.cos(math.pi / 6 + i * math.pi / 3),
                corner * math.sin(math.pi / 6 + i * math.pi / 3),
                z,
            )
        ],
    )
    for i in range(4):
        _screws(site, f"beam_l{i}")
    robot = mujoco.MjSpec.from_string(build_dual_body(job="roof", bolting=True))
    for name in DROP_STANDINS:
        robot.delete(robot.body(name))
    robot.delete(robot.geom("floor"))
    robot.delete(robot.texture("sky"))
    for light in list(robot.lights):
        robot.delete(light)
    robot.option.iterations = site.option.iterations
    robot.njmax, robot.nconmax = site.njmax, site.nconmax
    frame = site.worldbody.add_frame(pos=[ROBOT_X, BAY / 2, 0])
    site.attach(robot, prefix="", frame=frame)
    return site


def compile_first_bay() -> mujoco.MjModel:
    model = build_first_bay().compile()
    _, parts, _ = build_erection()
    crane = (model.geom_contype == 2) & (model.geom_conaffinity == 0)
    steel = (model.geom_contype == 1) & (model.geom_conaffinity == 3)
    # Crane geoms also meet the robot; steel and site geoms also meet its right-hand armor.
    model.geom_contype[crane] = 3
    model.geom_conaffinity[steel] = 7
    # Roof beams take the friction the robot's clamps were designed around.
    for name in parts:
        if name.startswith("beam"):
            mine = (model.geom_bodyid == model.body(name).id) & steel
            model.geom_friction[mine] = (0.6, 0.01, 0.001)
            model.geom_condim[mine] = 4
    return model


class Lockstep:
    """Advance shared physics once every working machine has issued its commands."""

    def __init__(self, step):
        self._physics = step
        self._gate = threading.Condition()
        self._working = self._waiting = self.count = 0
        self._flags: dict[str, int] = {}
        self.failure: BaseException | None = None

    def advance(self) -> None:
        with self._gate:
            if self.failure:
                raise RuntimeError("the other machine stopped") from self.failure
            self._waiting += 1
            if self._waiting >= max(self._working, 1):
                self._release()
                return
            turn = self.count
            self._gate.wait_for(lambda: self.count != turn or self.failure)
            if self.failure:
                raise RuntimeError("the other machine stopped") from self.failure

    def _release(self) -> None:
        self._physics()
        self._waiting = 0
        self.count += 1
        self._gate.notify_all()

    def signal(self, name: str) -> None:
        self._flags.setdefault(name, self.count)

    def seen(self, name: str) -> bool:
        """True from the step after the signal, whichever thread happens to run first."""
        return self._flags.get(name, math.inf) < self.count

    def together(self, *jobs) -> None:
        """Run one callable per machine to completion."""
        self._working = len(jobs)

        def work(job):
            try:
                job()
            except BaseException as error:  # noqa: BLE001  (handed to the caller below)
                with self._gate:
                    self.failure = self.failure or error
                    self._gate.notify_all()
            finally:
                with self._gate:
                    self._working -= 1
                    if self._working and self._waiting >= self._working and not self.failure:
                        self._release()

        threads = [threading.Thread(target=work, args=(job,)) for job in jobs]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        self._working = self._waiting = 0
        if self.failure:
            raise self.failure


class SiteCrane(Erector):
    def __init__(self, seed, scene, lockstep, record_hz=30):
        self.lockstep = lockstep
        super().__init__(seed, record_hz, scene)

    def _advance(self):
        self.lockstep.advance()

    def wait_for(self, signal):
        while not self.lockstep.seen(signal):
            self.step(self.state)

    def _polar(self, swing, reach, z, like):
        state = like.copy()
        state[:2] = PEDESTAL + reach * np.array([math.sin(swing), -math.cos(swing)])
        state[2] = z
        return state

    def feed(self, name, height):
        """Carry a roof beam round the outside of the frame and lay it on the robot's stands."""
        self.event(f"Crane hands over {label(name)}")
        self.clamp([name], self.grip_state(name, dyaw=self.parts[name].store[1]))
        self.lift_and_check()
        self.raise_to(4.2)
        goal = np.array([FEED_X, BAY / 2, height])
        above = self.grip_state(name, goal + [0, 0, 0.6])
        self.move(self._polar(FEED_SWING, FEED_REACH, 4.2, above))
        self.move(above)
        near = goal + [0, 0, 0.05]
        self.move(self.grip_state(name, near), speed=0.4)
        full = self._pose_error(name, near)
        self.survey(lambda: full()[:4])
        down = self.state.copy()
        down[2] -= 0.0495
        self.allowed.add("stand_0")
        self.allowed.add("stand_1")
        self.move(down, speed=0.12)
        self.hold(0.4)
        slip = self.release()
        self._placed(name, slip)
        self.move(self._polar(FEED_SWING, FEED_REACH, 4.2, self.state))
        self.lockstep.signal(f"fed {name}")
        # Back beside the truck, then up, high enough to cross the finished frames.
        self.move(self._polar(math.radians(-85), 8.0, 5.0, self.state))
        self.move(self._polar(math.radians(-85), 8.0, 8.0, self.state))

    def cross(self, side):
        """Swing over the frames to the racks on one side (+1 right, -1 left)."""
        level = self._polar(side * math.radians(95), 7.6, 8.0, self.state)
        level[3] = 0.0
        self.move(level)


class NoStraightPath(DualBodyError):
    """A straight arm move could not be planned. Nothing has moved yet."""


class SiteRobot(DualBodyRobot):
    """The dual-body robot working on the real steel in the shared scene."""

    belts = BOLTING_BELTS

    def __init__(self, seed, scene, plan_model, crane, lockstep):
        self.job = ROOF_JOB
        self.holding: frozenset = frozenset()  # contacts the inner hands keep during bolting
        self.model, self.data = scene
        self.crane, self.lockstep = crane, lockstep
        self.plan_model = plan_model
        self.plan_model.geom_margin[:] = 0.008
        self.plan = mujoco.MjData(self.plan_model)
        self.on_step, self.stage, self.beam = None, "Ready", "beam_l3"
        self.lowest_balance, self.peak_contact_depth = np.inf, 0.0
        self._beam_lifted, self.receipts, self.seed = False, [], seed
        self.arms = {f"{b}_{s}": self._arm(b, s) for b in BODIES for s in ("left", "right")}
        self._rng = np.random.default_rng(seed + 1)
        self._forks = np.zeros(2)
        self._own = self.model.body("carrier").id
        self._joined: set[str] = set()

    def place(self):
        """Starting pose, written before time starts."""
        rng = np.random.default_rng(self.seed + 100)
        for body in BODIES:
            for holster in self.belts[body]:
                adr = self._free(tool_name(body, holster))
                self.data.qpos[adr] += PARK
                self.data.qpos[adr : adr + 2] += rng.uniform(-0.0012, 0.0012, 2)
        self.data.qpos[self.model.joint("drive").qposadr[0]] = PARK
        self.data.ctrl[self.model.actuator("drive_servo").id] = PARK
        for arm in self.arms.values():
            self.data.qpos[arm.qpos] = TUCKED
        mujoco.mj_forward(self.model, self.data)
        for arm in self.arms.values():
            q = self._solve_free(arm, *self._ready_pose(arm))
            self.data.qpos[arm.qpos] = self.data.ctrl[arm.actuators] = q
        mujoco.mj_forward(self.model, self.data)
        assert len(READY) == 2

    def _advance(self):
        self.lockstep.advance()

    def pose(self, body, data=None):
        """Roof beams are drawn from the middle of their underside; report their centre."""
        position, rotation = super().pose(body, data)
        if body.startswith("beam_"):
            position = position + rotation[:, 2] * BEAM_DEPTH / 2
        return position, rotation

    def _collision(self, model, data, depth, allowed):
        return super()._collision(model, data, depth, allowed | self.holding)

    def _reach_line(self, arm, options, allowed, back_out=0.0):
        """Prefer postures that keep every joint off its stops.

        Lining up and aiming need room for small corrections afterwards. The search also starts
        from random postures, so an unlucky draw gets another; the last try uses the full range.
        """
        full = arm.limits
        for reserve in (JOINT_RESERVE, JOINT_RESERVE, 0.0):
            arm.limits = full + [reserve, -reserve]
            try:
                return super()._reach_line(arm, options, allowed, back_out)
            except DualBodyError:
                if not reserve:
                    raise
            finally:
                arm.limits = full

    def _beam_held(self):
        """Every hand carries load; on a stiff beam one jaw of a pair can momentarily unload."""
        return all(
            any(self._touching(self.beam, f"{arm.attached}_jaw_{k}") for k in "pn")
            for arm in self.arms.values()
        )

    def _machine_hits_work(self):
        """The forklift, girder, or a torso touching anything that is not the robot's own."""
        roots = self.model.body_rootid
        for contact in self.data.contact[: self.data.ncon]:
            if contact.dist > -0.001:
                continue
            pair = [int(self.model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2)]
            for i, other in (pair, pair[::-1]):
                if roots[i] == self._own and roots[other] != self._own:
                    names = self._name(i), self._name(other)
                    if names[0].endswith("_jack") and other == 0:
                        continue  # stabilizer pads stand on the ground
                    if names[1].endswith(("clamp", "driver", "hook")) or "_jaw_" in names[1]:
                        continue  # belt tools; the arm checks cover them
                    return names
        return None

    def wait_for(self, signal, allowed=frozenset()):
        while not self.lockstep.seen(signal):
            self._step(allowed)

    # Lining up --------------------------------------------------------------------------

    def _misses(self):
        """Bolt-hole offsets at the two ends: (across, along, up) in metres."""
        return [self.crane.misfit(f"{self.beam}_{end}")[2] for end in "ab"]

    def _nudge(self, along, yaw, allowed):
        """Shift and turn the held beam a little with all four arms together."""
        centre = self.pose(self.beam)[0]
        c, s = math.cos(yaw), math.sin(yaw)
        turn = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        self._sync()
        moves = []
        for arm in self.arms.values():
            start = self.data.ctrl[arm.actuators] - arm.trim
            self.plan.qpos[arm.qpos] = start
            mujoco.mj_kinematics(self.plan_model, self.plan)
            here, facing = self.flange(arm, self.plan)
            goal = centre + turn @ (here - centre) + [0, along, 0]
            q = self._ik(arm, goal, turn @ facing, start)
            if q is None or np.abs(q - start).max() > 0.15:
                raise DualBodyError(f"{arm.id}: cannot nudge the beam into line.")
            moves.append(Move(arm, np.array([start, q]), 0.1, allowed))
        self._drive(moves)

    def _line_up(self, allowed):
        """Bring the measured holes over their seats with the boom and the arms."""
        for _ in range(4):
            a, b = self._misses()
            across, along = (a + b)[:2] / 2
            yaw = -(b - a)[0] / BAY
            if max(np.hypot(*a[:2]), np.hypot(*b[:2])) < 0.0010:
                return
            if abs(across) > 0.06 or abs(along) > 0.06 or abs(yaw) > 0.03:
                raise DualBodyError("The beam is too far out of line to correct.")
            self.carriage(0.8, allowed, reach=float(self._forks[0]) - across)
            if abs(along) > 0.0005 or abs(yaw) > 0.0001:
                self._nudge(-along, -yaw, allowed)

    # Bolting ----------------------------------------------------------------------------

    def _outer(self):
        """The hand of each body nearest its end of the beam; these wear the drivers."""
        return ["a_left", "b_right"]

    def _tip(self, arm, data=None):
        """Socket face of an arm's driver."""
        data = data or self.data
        return data.site_xpos[self.model.site(f"{arm.body}_driver_tip").id].copy()

    def _height(self, arm, q):
        self.plan.qpos[arm.qpos] = q
        mujoco.mj_kinematics(self.plan_model, self.plan)
        return float(self.flange(arm, self.plan)[0][2])

    def _nose_through(self, arm):
        """Contacts to ignore when planning a driver's way down onto a bolt.

        The planner draws the nose fully out, so it is let through the bolt and the steel below
        it. The live check still stops the run if the socket touches either.
        """
        frames = ("rafter_al", "rafter_bl", "column_al", "column_bl")
        steel = {self.model.body(n).id for n in (self.beam, *frames)}
        below = [i for i in range(self.model.nbody) if self.model.body_rootid[i] in steel]
        nose = self.model.body(f"{arm.body}_driver_nose").id
        return self.holding | {frozenset((nose, i)) for i in below}

    def _slide(self, arm, shift, speed=DOCK_SPEED):
        """A straight move of one arm by `shift` metres, holding its heading."""
        self._sync()
        arm.grip = self._relative(arm, arm.attached)  # the tool shifts a little in its bore
        start = self.data.ctrl[arm.actuators] - arm.trim
        self.plan.qpos[arm.qpos] = start
        mujoco.mj_kinematics(self.plan_model, self.plan)
        here, facing = self.flange(arm, self.plan)
        path = self._line(arm, start, [here, here + shift], facing, self._nose_through(arm))
        if path is None:
            raise NoStraightPath(f"{arm.id}: no straight path for the driver.")
        return Move(arm, path, speed)

    def _spin_drivers(self, speed):
        for body in BODIES:
            self.data.ctrl[self.model.actuator(f"{body}_driver_motor").id] = -speed

    def _match_flats(self, arms, screws):
        """Turn each empty socket until its flats are square with the bolt head's."""
        sixth = math.pi / 3

        def error(end):
            x = self.pose(f"{arms[end].body}_driver_nose")[1][:, 0]
            head = self.pose(screws[end])[1][:, 0]
            turn = math.atan2(head[1], head[0]) - math.atan2(x[1], x[0])
            return (turn + sixth / 2) % sixth - sixth / 2

        def square():
            for end, arm in arms.items():
                servo = self.model.actuator(f"{arm.body}_driver_motor").id
                self.data.ctrl[servo] = np.clip(6 * error(end), -2, 2)
            return all(abs(error(end)) < 0.01 for end in arms)

        self._until(square, 3.0, "a socket did not line up with its bolt head")
        self._spin_drivers(0.0)

    def _aim(self, arms, screws):
        """Centre each socket over its bolt; a tool sits a little loose in its bore.

        The bolt is measured every time, because the seated beam can still creep a little.
        """
        for _ in range(10):
            miss = {end: self.pose(screws[end])[0] - self._tip(arm) for end, arm in arms.items()}
            worst = max(float(np.hypot(*m[:2])) for m in miss.values())
            if worst < 0.0005:
                break
            self._drive([self._slide(arm, miss[end] * [1, 1, 0], 0.1) for end, arm in arms.items()])
        return worst

    def _approach(self, arms, screws, heads, press):
        """Bring each socket over the beam, aim it, and lower it to just above its bolt."""
        for final in (False, False, True):
            arrive = []
            for end, arm in arms.items():
                reach = self.pose(arm.attached)[1].T @ (self._tip(arm) - self.pose(arm.attached)[0])
                offset, turn = arm.grip = self._relative(arm, arm.attached)
                options = []
                for heading in np.arange(8) * math.pi / 4:
                    c, s = math.cos(heading), math.sin(heading)
                    facing = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.0]])
                    tool = facing @ turn
                    goal = heads[end] + [0, 0, 0.03] - facing @ offset - tool @ reach
                    stops = [goal + [0, 0, z] for z in (0.20, 0.18, -0.016 - press)]
                    options.append((stops, facing))
                # Plan all the way down, so the posture is known to fit; stop above the beam to aim.
                transit, line, _ = self._reach_line(arm, options, self._nose_through(arm))
                above = min(
                    range(len(line)), key=lambda i: abs(self._height(arm, line[i]) - stops[1][2])
                )
                arrive.append((Move(arm, transit), Move(arm, line[: above + 1], DOCK_SPEED)))
            self.run([a for a, _ in arrive])
            self.run([b for _, b in arrive])
            self._match_flats(arms, screws)
            self._aim(arms, screws)
            try:
                lower = [self._slide(arm, np.array([0, 0, -0.196]), 0.2) for arm in arms.values()]
            except NoStraightPath:  # still clear above the beam, so try other postures
                if final:
                    raise
                continue
            self._drive(lower)
            return

    def _run_in(self, name, k):
        """Drive bolt `k` at both ends of the beam together until both drivers stall."""
        arms = {end: self.arms[arm] for end, arm in zip("ba", self._outer())}
        screws = {end: f"screw_{name}_{end}{k}" for end in arms}
        tight = FLANGE + HEAD_HEIGHT - BEAM_DEPTH / 2  # head top when home, from the beam centre
        beam, rot = self.pose(name)
        up = rot[:, 2]
        heads = {
            end: self.pose(screw)[0] * [1, 1, 0]
            + [0, 0, (beam + up * tight)[2] + TURNS * THREAD]
            for end, screw in screws.items()
        }  # fmt: skip
        contacts = set()
        for end, arm in arms.items():
            screw = self.model.body(screws[end]).id
            contacts |= {frozenset((screw, i)) for i in self._tool_bodies(arm.attached)}
        allowed = frozenset(contacts)
        # From just above the head to where the spring still pushes once the bolt is home.
        press = 0.014 + TURNS * THREAD + 0.25 * NOSE_TRAVEL * SCALE
        self._approach(arms, screws, heads, press)
        down = np.array([0, 0, -press])

        def seated():
            return all(
                self.pose(screws[e])[0][2] + HEAD_HEIGHT - self._tip(a)[2] > -0.002
                for e, a in arms.items()
            )

        for tries in range(1, 5):
            aim = self._aim(arms, screws)
            self.holding |= allowed
            self._drive([self._slide(arm, down, 0.04) for arm in arms.values()])
            if seated():
                break
            self._drive([self._slide(arm, -down, 0.1) for arm in arms.values()])
            self.holding -= allowed
            self._match_flats(arms, screws)
        else:
            raise DualBodyError(f"{name}: a socket would not go onto its bolt head.")
        self._spin_drivers(SPIN)
        turn = {e: self.data.joint(f"{s}_turn") for e, s in screws.items()}
        motor = {e: self.data.actuator(f"{a.body}_driver_motor") for e, a in arms.items()}
        self._until(
            lambda: all(
                abs(float(turn[e].qpos[0])) > 2 * math.pi * TURNS - 0.05
                and abs(float(motor[e].force[0])) > TIGHT_NM
                for e in arms
            ),
            6.0,
            "a bolt did not come tight",
        )
        for end in arms:
            self.crane.bolt(f"{name}_{end}", only=k)
        self.hold(0.2)
        for end, arm in arms.items():
            self._receipt(
                "drive_bolt",
                screws[end].removeprefix("screw_"),
                arm.id,
                turns=round(abs(float(turn[end].qpos[0])) / (2 * math.pi), 2),
                stall_torque_nm=round(abs(float(motor[end].force[0])), 1),
                socket_aim_mm=round(aim * 1000, 2),
                tries=tries,
            )
        self._spin_drivers(0.0)
        self.hold(0.2)
        self._drive([self._slide(arm, np.array([0, 0, 0.23])) for arm in arms.values()])
        self.holding -= allowed

    def _until(self, done, seconds, problem):
        for _ in range(round(seconds / self.model.opt.timestep)):
            if done():
                return
            self._step(frozenset())
        raise DualBodyError(f"{self.beam}: {problem}.")

    def _bolt_down(self, name, moves, allowed):
        """Inner hands hold the seated beam; outer hands swap to drivers and run its bolts in."""
        outer = [self.arms[i] for i in self._outer()]
        for end in "ab":
            plane, gap, _ = self.crane.misfit(f"{name}_{end}")
            if plane > self.crane.joints[f"{name}_{end}"].tolerance or gap > 0.004:
                raise DualBodyError(f"{name}: the holes do not line up, so no bolt can start.")
        self.holding, self._beam_lifted = allowed, False
        self._jaws(False, outer)
        self.hold(0.6)
        self.run([Move(v.arm, v.path[::-1], DOCK_SPEED) for v in moves if v.arm in outer])
        ids = [arm.id for arm in outer]
        self.crane.event("Robot swaps two clamps for drivers")
        self.ready(ids)
        self.stow(ids)
        self.attach(dict.fromkeys(ids, "driver"))
        self.crane.event(f"Robot drives the bolts in {label(name)}")
        for k in range(2):
            self._run_in(name, k)
        self.ready(ids)
        inner = [arm for arm in self.arms.values() if arm not in outer]
        self._jaws(False, inner)
        self.hold(0.6)
        self.run([Move(v.arm, v.path[::-1], DOCK_SPEED) for v in moves if v.arm in inner])
        self.holding = frozenset()
        self.hold(0.4)

    def back_to_clamps(self):
        """Trade the drivers for clamps again, ready for the next beam."""
        self.stow(self._outer())
        self.attach(dict.fromkeys(self._outer(), "clamp"))
        self.ready()

    def set_beam(self, name):
        """Take one beam off the stands, set it on the frames, and bolt it while still held."""
        self.beam = name
        self.wait_for(f"fed {name}")
        self.crane.event(f"Robot takes {label(name)}")
        self.drive(0.0)
        self.stabilizers(True)
        self.carriage(1.5, lift=ROOF_PICK_LIFT)
        allowed = self._beam_contacts()
        moves = self._grip_beam(allowed)
        self._raise_beam(0.3, allowed)
        joints = [f"{name}_{end}" for end in "ab"]
        seat = np.mean(
            [
                self.crane.points(self.crane.joints[j].other, self.crane.joints[j].other_points)
                for j in joints
            ],
            axis=(0, 1),
        )
        underside = self.pose(name)[0][2] - BEAM_DEPTH / 2
        rise = self.lift_height() + seat[2] + ROOF_CLEARANCE - underside
        self.carriage(12.0, allowed, lift=rise)
        self.wait_for(f"clear {name}", allowed)
        self.crane.event(f"Robot sets {label(name)}")
        self.stabilizers(False, allowed)
        here = float(self.data.joint("drive").qpos[0])
        reach = EAVE_REACH if name.endswith("0") else ROOF_REACH
        self.drive(here + seat[0] - reach - self.pose(name)[0][0], allowed)
        if not self._beam_held():
            raise DualBodyError("A clamp lost the beam while driving.")
        self.stabilizers(True, allowed)
        self.carriage(6.0, allowed, reach=reach)
        gap = np.mean([m[2] for m in self._misses()])
        self.carriage(3.0, allowed, lift=self.lift_height() - gap + 0.05)
        self._line_up(allowed)
        margin = self._balance()[0]
        gap = np.mean([m[2] for m in self._misses()])
        self.carriage(2.0, allowed, lift=self.lift_height() - gap - 0.003)
        self._bolt_down(name, moves, allowed)
        self._receipt("set_roof_beam", name, "all", tipping_margin_m=round(margin, 2))
        self.carriage(1.5, lift=self.lift_height() + 0.35)
        self.carriage(6.0, reach=0.0)
        self.stabilizers(False)
        self.drive(PARK)
        self.lockstep.signal(f"out {name}")
        self.carriage(10.0, lift=0.0)
        self.ready()
        self.lockstep.signal(f"parked {name}")


class FirstBay:
    """Both machines, one physics state."""

    def __init__(self, seed=0, record_hz=30):
        self.model = compile_first_bay()
        self.data = mujoco.MjData(self.model)
        self.lockstep = Lockstep(lambda: mujoco.mj_step(self.model, self.data))
        scene = self.model, self.data
        self.crane = SiteCrane(seed, scene, self.lockstep, record_hz)
        self.robot = SiteRobot(seed, scene, compile_first_bay(), self.crane, self.lockstep)
        self.robot.place()
        self.stand_top = float(
            max(
                self.data.geom_xpos[i][2] + self.model.geom_size[i][2]
                for i in range(self.model.ngeom)
                if self.model.body(self.model.geom_bodyid[i]).name == "stand_0"
            )
        )

    def frames(self):
        crane = self.crane
        crane.hold(0.5)
        for f in ("a", "b"):
            crane.column(f"column_{f}l")
            crane.column(f"column_{f}r")
            crane.half_rafter(f"rafter_{f}l", True)
            crane.half_rafter(f"rafter_{f}r", False)
            crane.rafter(f)
        up = crane.state.copy()
        up[2] += 0.25
        crane.move(up)
        crane.move(crane._polar(math.radians(-85), 7.6, 8.0, crane.state))

    def equip(self):
        self.crane.event("Robot takes four beam clamps from its belts")
        self.robot.attach({arm: "clamp" for arm in self.robot.arms})
        self.robot.ready()

    def _crane_roof(self, order):
        crane, previous = self.crane, None
        for i in order:
            if previous:
                crane.wait_for(f"out {previous}")
                crane.cross(-1)
                crane.wait_for(f"parked {previous}")
            left = f"beam_l{i}"
            crane.feed(left, self.stand_top + 0.0005)
            crane.cross(1)
            self.lockstep.signal(f"clear {left}")
            crane.beam(f"beam_r{3 - i}")
            crane.move(crane._polar(math.radians(60), 7.6, 8.0, crane.state))
            previous = left

    def _robot_roof(self, order):
        self.equip()
        for i in order:
            if i != order[0]:
                self.robot.back_to_clamps()
            self.robot.set_beam(f"beam_l{i}")
        self.crane.event("Robot hangs its tools back on its belts")
        self.robot.stow(self.robot.arms)
        self.robot.ready()
        if not self.robot.belt_ready():
            raise DualBodyError("A belt tool moved after it was returned.")

    def roof(self, order=(3, 2, 1, 0)):
        self.lockstep.together(lambda: self._crane_roof(order), lambda: self._robot_roof(order))
        self.crane.brace()
        self.crane.event("First bay standing")
        self.crane.hold(5.0)

    def sequence(self):
        self.frames()
        self.roof()

    def report(self):
        report = self.crane.report()
        report["robot_receipts"] = self.robot.receipts
        report["beams_set_by_robot"] = sum(
            r["action"] == "set_roof_beam" for r in self.robot.receipts
        )
        return report


FAILURES = (ErectionError, DualBodyError)
