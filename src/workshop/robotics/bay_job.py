"""The whole first-bay job: the crane, the robot, and the order they work in."""

from __future__ import annotations

import math

import mujoco

from .brace_rods import ROBOT_RODS, SPOOL_CORE, rod_parts
from .dual_body_control import DualBodyError
from .erection_control import ErectionError
from .first_bay import Lockstep, SiteCrane, compile_first_bay
from .rod_fitting import LEFT_WALL_DONE, RodRobot


class FirstBay:
    """Both machines, one physics state."""

    def __init__(self, seed=0, record_hz=30):
        self.model = compile_first_bay()
        self.data = mujoco.MjData(self.model)
        self.lockstep = Lockstep(lambda: mujoco.mj_step(self.model, self.data))
        scene = self.model, self.data
        self.crane = SiteCrane(seed, scene, self.lockstep, record_hz)
        self.crane.add_loads(rod_parts())
        self.robot = RodRobot(seed, scene, compile_first_bay(), self.crane, self.lockstep)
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
        crane.wait_for(f"parked {previous}")

    def _crane_rods(self):
        """Hand the robot the left wall's rods one at a time, then stay out of its way."""
        crane, previous = self.crane, None
        for rod in ROBOT_RODS:
            if previous:
                crane.wait_for(f"parked {previous}")
            crane.cross(-1)
            crane.feed(rod, self.stand_top + 0.0005 + SPOOL_CORE)
            previous = rod
        crane.wait_for(LEFT_WALL_DONE)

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

    def bracing(self):
        """The robot fits the left wall's rods. The rest appear without an installer."""
        self.lockstep.together(self._crane_rods, self.robot.brace_left_wall)
        self.crane.brace(done=[self.crane.rods[ROBOT_RODS[0]].panel])
        self.crane.event("First bay standing")
        self.crane.hold(5.0)
        self.crane.check_rods()

    def sequence(self):
        self.frames()
        self.roof()
        self.bracing()

    def report(self):
        report = self.crane.report()
        report["robot_receipts"] = self.robot.receipts
        report["beams_set_by_robot"] = sum(
            r["action"] == "set_roof_beam" for r in self.robot.receipts
        )
        return report


FAILURES = (ErectionError, DualBodyError)
