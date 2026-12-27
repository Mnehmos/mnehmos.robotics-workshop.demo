import math

import mujoco
import numpy as np
import pytest

from workshop.robotics.bay_job import FirstBay
from workshop.robotics.brace_rods import LEAD, ROBOT_RODS, SPOOL_CORE, installed
from workshop.robotics.erection import BAY
from workshop.robotics.erection_control import ROD_TENSION
from workshop.robotics.first_bay import FEED_X
from workshop.robotics.rod_fitting import LEFT_WALL_DONE


def _put(site, name, position, matrix):
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, np.asarray(matrix, float).ravel())
    site.data.joint(f"free_{name}").qpos[:] = [*position, *quat]


@pytest.fixture
def left_wall():
    """A site that starts with only its two left columns standing, and bolted down."""
    site = FirstBay(0, record_hz=0)
    for name in ("column_al", "column_bl"):
        _put(site, name, site.crane.parts[name].goal, np.eye(3))
    mujoco.mj_forward(site.model, site.data)
    for name in ("column_al", "column_bl"):
        site.crane.bolt(f"{name}_base")
    return site


def test_rods_drop_into_their_brackets_and_stay_upright(left_wall):
    robot = left_wall.robot
    for rod in ROBOT_RODS:
        middle, turn = installed(rod)
        _put(left_wall, rod, middle + [0, 0, 0.012], turn)  # just below the bracket lips
    mujoco.mj_forward(left_wall.model, left_wall.data)
    left_wall.crane.hold(1.5)
    for rod in ROBOT_RODS:
        assert robot.seated(rod)
        assert robot.pose(rod)[1][0, 0] > 0.99  # its take-up still faces the robot
        assert np.linalg.norm(robot.data.joint(f"free_{rod}").qvel) < 0.01


@pytest.mark.parametrize("upper, lower", [(0.010, 0.0), (0.0, 0.010), (0.010, 0.010)])
def test_a_rod_that_arrives_short_of_the_wall_still_slides_in(left_wall, upper, lower):
    rod = ROBOT_RODS[0]
    middle, turn = installed(rod)
    askew = (upper - lower) / 4.3  # over the length between the brackets, near enough
    c, s = math.cos(askew), math.sin(askew)
    around = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    _put(left_wall, rod, middle + [-(upper + lower) / 2, 0, 0.040], around @ turn)
    mujoco.mj_forward(left_wall.model, left_wall.data)
    left_wall.crane.hold(1.5)
    assert left_wall.robot.seated(rod)


def test_a_take_up_tightens_its_rod_and_does_not_run_back(left_wall):
    crane, robot, rod = left_wall.crane, left_wall.robot, ROBOT_RODS[0]
    _put(left_wall, rod, *installed(rod))
    mujoco.mj_forward(left_wall.model, left_wall.data)
    robot.take_ups[rod] = crane.rod_length(rod) + 0.001
    crane.fit_rod(rod, robot.take_ups[rod])
    turn = left_wall.data.joint(f"{rod}_turn")
    robot.hold(0.1)
    assert crane.rod_tension(rod) == 0
    for _ in range(300):  # a slow driver that stalls well short of the full 5 kN
        turn.qfrc_applied[0] = float(np.clip(-4.0 * (6.0 + turn.qvel[0]), -6.0, 0.0))
        robot.hold(0.01)
    turn.qfrc_applied[0] = 0.0
    robot.hold(0.1)
    pull, turned = crane.rod_tension(rod), abs(float(turn.qpos[0]))
    assert turned * LEAD / (2 * math.pi) > 0.001
    assert 500 < pull < ROD_TENSION
    robot.hold(0.5)
    assert crane.rod_tension(rod) == pytest.approx(pull, rel=0.05)


@pytest.mark.scenario
def test_robot_hangs_and_tightens_both_rods_of_the_left_wall(left_wall):
    robot, signal = left_wall.robot, left_wall.lockstep.signal

    def lay(rod):  # in place of the crane
        height = left_wall.stand_top + SPOOL_CORE + 0.0005
        _put(left_wall, rod, (FEED_X, BAY / 2, height), np.eye(3))
        left_wall.data.joint(f"free_{rod}").qvel[:] = 0
        mujoco.mj_forward(left_wall.model, left_wall.data)
        signal(f"fed {rod}")

    def heard(name):
        signal(name)
        if name == f"parked {ROBOT_RODS[0]}":
            lay(ROBOT_RODS[1])

    left_wall.lockstep.signal = heard
    lay(ROBOT_RODS[0])
    robot.brace_left_wall()
    assert left_wall.lockstep._flags[LEFT_WALL_DONE]
    done = [(r["action"], r["subject"]) for r in robot.receipts]
    for action in ("lift_rod", "hang_rod", "tighten_rod"):
        assert [s for a, s in done if a == action] == list(ROBOT_RODS)
    for rod in ROBOT_RODS:
        assert robot.seated(rod)
        assert left_wall.crane.rod_tension(rod) == pytest.approx(ROD_TENSION, rel=0.05)
    assert robot.belt_ready()


def test_stabilizer_feet_come_down_clear_of_the_rod_brackets(left_wall):
    model, data = left_wall.model, left_wall.data
    data.joint("drive").qpos[0] = 5.212  # where the robot sets the second roof beam from the ridge
    for side in ("left", "right"):
        data.joint(f"stabilizer_{side}_reach").qpos[0] = left_wall.robot.leg_reach
    feet = [i for i in range(model.ngeom) if "_jack" in model.body(model.geom_bodyid[i]).name]
    steel = [
        i
        for i in range(model.ngeom)
        if model.body(model.geom_bodyid[i]).name in ("column_al", "column_bl")
        and model.geom_contype[i]
    ]
    for depth in np.linspace(0, 0.32, 5):
        for side in ("left", "right"):
            data.joint(f"stabilizer_{side}_jack").qpos[0] = depth
        mujoco.mj_forward(model, data)
        gap = min(mujoco.mj_geomDistance(model, data, a, b, 1.0, None) for a in feet for b in steel)
        assert gap > 0.05
