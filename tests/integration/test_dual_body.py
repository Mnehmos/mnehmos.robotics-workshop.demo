import mujoco
import numpy as np
import pytest

from workshop.robotics.dual_body import BODIES, HOLSTERS, arm_prefix, build_dual_body, tool_name
from workshop.robotics.dual_body_control import DualBodyError, DualBodyRobot


def test_two_bodies_each_have_a_belt_and_two_attachment_points():
    model = mujoco.MjModel.from_xml_string(build_dual_body())
    for body in BODIES:
        assert model.body(f"{body}_torso").id > 0
        for side in ("left", "right"):
            assert model.site(f"{arm_prefix(body, side)}flange").id >= 0
        for holster in HOLSTERS:
            assert model.body(f"{body}_{holster.name}_holster").id > 0
            joint = model.joint(f"free_{tool_name(body, holster)}")
            assert joint.type[0] == mujoco.mjtJoint.mjJNT_FREE


def test_nothing_but_contact_can_hold_a_tool():
    model = mujoco.MjModel.from_xml_string(build_dual_body())
    assert model.neq == 0  # no weld, connect, or coupling anywhere
    for body in BODIES:
        for holster in HOLSTERS:
            root = model.body(tool_name(body, holster)).id
            assert not model.body_gravcomp[model.body_rootid == root].any()


def test_a_locked_hand_falls_when_its_pawls_open():
    robot = DualBodyRobot(0)
    arm = robot.arms["a_left"]
    robot.attach({"a_left": "clamp"})
    before = robot.pose(arm.attached)[0][2]
    robot.hold(0.5)
    assert abs(robot.pose(arm.attached)[0][2] - before) < 0.001
    robot._pawls([arm], False)
    robot._collision = lambda *args: None  # the dropped hand may brush the robot
    robot.hold(0.4)
    assert before - robot.pose(arm.attached)[0][2] > 0.05
    with pytest.raises(DualBodyError, match="not locked"):
        robot._check_attached(arm)


def test_the_beam_is_a_real_structural_section():
    model = mujoco.MjModel.from_xml_string(build_dual_body())
    beam = model.body("beam")
    assert beam.mass[0] == pytest.approx(38.7 * 5.8, rel=1e-3)  # W12x26, 5.8 m
    assert model.body_gravcomp[beam.id] == 0


def test_the_carrier_will_not_drive_on_its_outriggers():
    robot = DualBodyRobot(0)
    robot.outriggers(True)
    with pytest.raises(DualBodyError, match="outriggers"):
        robot.drive(0.0)


@pytest.mark.scenario
@pytest.mark.parametrize("seed", [0, 5])
def test_full_belt_and_beam_sequence(seed):
    # Both seeds once jammed a hand on its fork: servo sag left it 1.9 mm off the slot.
    robot = DualBodyRobot(seed)
    robot.demonstrate()
    actions = [receipt["action"] for receipt in robot.receipts]
    assert actions.count("attach") == actions.count("stow") == 8
    assert "lift" in actions and "lower" in actions
    drives = [r["evidence"] for r in robot.receipts if r["action"] == "drive"]
    assert [("beam" in drive["carrying"]) for drive in drives] == [False, True, True]
    assert min(drive["least_tipping_margin_m"] for drive in drives) > 1.0
    assert robot.belt_ready()
    assert np.abs(robot.data.qvel).max() < 0.05
