import threading

import mujoco
import pytest

from workshop.robotics.dual_body import JOBS
from workshop.robotics.erection import BAY
from workshop.robotics.first_bay import FEED_X, FirstBay, Lockstep, compile_first_bay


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
