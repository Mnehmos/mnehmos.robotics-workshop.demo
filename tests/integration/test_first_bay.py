import math
import threading

import mujoco
import numpy as np
import pytest

from workshop.robotics.bay_job import FirstBay
from workshop.robotics.dual_body import JOBS
from workshop.robotics.erection import BAY
from workshop.robotics.first_bay import (
    FEED_X,
    THREAD,
    TIGHT_NM,
    TURNS,
    Lockstep,
    compile_first_bay,
)


def _may_touch(model, a, b):
    a, b = model.geom(a).id, model.geom(b).id
    return bool(
        model.geom_contype[a] & model.geom_conaffinity[b]
        or model.geom_contype[b] & model.geom_conaffinity[a]
    )


def test_lockstep_waits_for_both_machines_and_reports_a_failure():
    steps = []
    clock = Lockstep(lambda: steps.append(threading.active_count()))

    def work(count):
        for _ in range(count):
            clock.advance()

    clock.together(lambda: work(50), lambda: work(80))
    assert len(steps) == 80

    def fail():
        clock.advance()
        raise ValueError("stopped")

    with pytest.raises(ValueError, match="stopped"):
        clock.together(lambda: work(50), fail)


def test_scene_holds_both_machines_and_no_stand_in_steel():
    model = compile_first_bay()
    names = {model.body(i).name for i in range(model.nbody)}
    assert {"turret", "carrier", "a_torso", "b_torso", "column_al", "beam_l3", "stand_0"} <= names
    assert not {"beam", "frame_0", "frame_1"} & names
    # Every robot shell meets the steel, whichever arm it belongs to, and the crane.
    shells = [
        i
        for i in range(model.ngeom)
        if model.geom_contype[i] in (2, 4) and model.geom_conaffinity[i] in (2, 4)
    ]
    assert shells
    steel = next(
        i
        for i in range(model.ngeom)
        if model.body(model.geom_bodyid[i]).name == "beam_l0" and model.geom_contype[i]
    )
    for shell in shells:
        assert _may_touch(model, shell, steel)
    mast = next(
        i
        for i in range(model.ngeom)
        if model.body(model.geom_bodyid[i]).name == "wrist" and model.geom_contype[i]
    )
    torso = next(
        i
        for i in range(model.ngeom)
        if model.body(model.geom_bodyid[i]).name == "a_torso" and model.geom_contype[i]
    )
    assert _may_touch(model, mast, torso)
    # Nothing but bolts and the robot's own finger-free joints may be a constraint.
    connects = model.eq_type == int(mujoco.mjtEq.mjEQ_CONNECT)
    assert not model.eq_active0[connects].any()


@pytest.mark.scenario
def test_crane_hands_a_roof_beam_to_the_robot():
    site = FirstBay(0, record_hz=0)
    robot, name = site.robot, "beam_l3"
    site.crane.move(site.crane._polar(-1.5, 7.6, 8.0, site.crane.state))
    site.lockstep.together(
        lambda: site.crane.feed(name, site.stand_top + 0.0005),
        site.equip,
    )
    laid, _ = robot.pose(name)
    assert abs(laid[0] - FEED_X) < 0.005 and abs(laid[1] - BAY / 2) < 0.005
    robot.beam = name
    robot.drive(0.0)
    robot.stabilizers(True)
    robot.carriage(1.5, lift=0.2)
    allowed = robot._beam_contacts()
    robot._grip_beam(allowed)
    robot._raise_beam(0.3, allowed)
    assert robot.pose(name)[0][2] - JOBS["roof"].depth_m / 2 > site.stand_top + 0.25


def test_a_carried_beam_may_only_touch_its_hands_and_its_seats():
    site = FirstBay(0, record_hz=0)
    robot, name = site.robot, "beam_l3"
    # Put the beam inside a rafter that it has no business touching yet.
    site.data.joint("free_rafter_al").qpos[:3] = [-3.0, 0.0, 9.0]
    mujoco.mj_forward(site.model, site.data)
    rafter = site.model.body("rafter_al").id
    solid = [
        i
        for i in range(site.model.ngeom)
        if site.model.geom_bodyid[i] == rafter and site.model.geom_contype[i]
    ]
    target = site.data.geom_xpos[solid[0]]
    site.data.joint(f"free_{name}").qpos[:3] = target
    mujoco.mj_forward(site.model, site.data)
    assert robot._load_hits_work() is None  # not in the robot's hands
    robot.load = name
    assert robot._load_hits_work() == (name, "rafter_al")
    robot.load_rests = frozenset({"rafter_al"})
    assert robot._load_hits_work() is None


def test_a_roof_bolt_goes_down_only_when_it_is_turned():
    model = compile_first_bay()
    data = mujoco.MjData(model)
    screw = "screw_beam_l3_a0"
    feed, turn = data.joint(f"{screw}_feed"), data.joint(f"{screw}_turn")
    feed.qfrc_applied[0] = -100.0  # as hard as the driver's spring pushes
    for _ in range(250):
        mujoco.mj_step(model, data)
    assert abs(turn.qpos[0]) < 0.01 and abs(feed.qpos[0]) < 0.001
    feed.qfrc_applied[0] = 0.0
    turn.qfrc_applied[0] = -10.0
    for _ in range(1500):
        mujoco.mj_step(model, data)
    assert turn.qpos[0] == pytest.approx(-2 * math.pi * TURNS, abs=0.05)
    assert feed.qpos[0] == pytest.approx(-TURNS * THREAD, abs=0.0005)


@pytest.mark.scenario
def test_two_drivers_run_a_pair_of_bolts_tight():
    # The beam waits on the robot's stands, so only the bolting is tried here.
    site = FirstBay(0, record_hz=0)
    robot, name = site.robot, "beam_l3"
    start = site.data.joint(f"free_{name}").qpos
    start[:] = [FEED_X, BAY / 2, site.stand_top + 0.0005, 1, 0, 0, 0]
    mujoco.mj_forward(site.model, site.data)
    robot.beam = name
    fastened = []
    site.crane.bolt = lambda joint, only=None: fastened.append((joint, only))
    robot.attach({"a_left": "driver", "b_right": "driver"})
    robot.drive(0.0)
    robot.stabilizers(True)
    robot.carriage(1.5, lift=0.2)
    robot._run_in(name, 0)
    assert sorted(fastened) == [("beam_l3_a", 0), ("beam_l3_b", 0)]
    driven = [r["evidence"] for r in robot.receipts if r["action"] == "drive_bolt"]
    assert len(driven) == 2
    for bolt in driven:
        assert bolt["turns"] == pytest.approx(TURNS, abs=0.02)
        assert bolt["stall_torque_nm"] > TIGHT_NM
    loose = [site.data.joint(f"screw_{name}_{end}1_turn").qpos[0] for end in "ab"]
    assert np.abs(loose).max() < 0.5
