import mujoco
import numpy as np
import pytest

from workshop.robotics.dual_body import BODIES, HOLSTERS, arm_prefix, build_dual_body, tool_name
from workshop.robotics.dual_body_control import DualBodyError, DualBodyRobot, Move
from workshop.robotics.reach_forklift import boom_joints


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


def test_arms_whose_moves_cross_take_turns():
    robot = DualBodyRobot(0)
    path = np.array([np.zeros(7), np.ones(7)])
    first, second = (Move(robot.arms[i], path) for i in ("a_left", "a_right"))

    def blocked(poses, depth, allowed=frozenset()):
        here = {arm.id: q[0] for arm, q in poses}
        return ("a", "b") if here["a_left"] > 0 and here["a_right"] < 1 else None

    robot._blocked = blocked  # the left arm can move only once the right one is out of its way
    assert [move.arm.id for move in robot._take_turns([first, second])] == ["a_right", "a_left"]


def test_the_beam_is_a_real_structural_section():
    model = mujoco.MjModel.from_xml_string(build_dual_body())
    beam = model.body("beam")
    assert beam.mass[0] == pytest.approx(38.7 * 5.8, rel=1e-3)  # W12x26, 5.8 m
    assert model.body_gravcomp[beam.id] == 0


def test_the_forklift_will_not_drive_on_its_stabilizers():
    robot = DualBodyRobot(0)
    robot.stabilizers(True)
    with pytest.raises(DualBodyError, match="stabilizers"):
        robot.drive(0.0)


def test_the_boom_keeps_the_forks_level_on_a_straight_lift():
    robot = DualBodyRobot(0)
    start, _ = robot.pose("yoke")
    robot.stabilizers(True)
    robot.carriage(4.0, lift=2.0)
    here, facing = robot.pose("yoke")
    assert here - start == pytest.approx([0, 0, 2.0], abs=0.01)
    assert facing[2, 2] == pytest.approx(1.0, abs=1e-5)
    with pytest.raises(DualBodyError, match="outside its travel"):
        robot.carriage(1.0, reach=6.0)


def test_reaching_out_brings_the_tipping_edge_closer():
    robot = DualBodyRobot(0)
    margins = []
    for reach in (0.0, 1.0, 2.0):
        for name, value in boom_joints(reach / 2, 1.0).items():
            robot.data.joint(name).qpos[0] = value * (2 if name.startswith("boom_") else 1)
        mujoco.mj_forward(robot.model, robot.data)
        robot.data.qacc[:] = 0
        margins.append(robot.balance())
    assert margins[0] > margins[1] > margins[2] > 0.3


@pytest.mark.scenario
@pytest.mark.parametrize("seed, seat", [(4, 0), (7, 3)])
def test_roof_beam_is_set_on_its_seats(seed, seat):
    # Both seeds once hung a clamp crooked: it had slid in its bore on the way to the belt.
    robot = DualBodyRobot(seed, "roof")
    robot.demonstrate_roof(seat)
    (placed,) = (r["evidence"] for r in robot.receipts if r["action"] == "set_roof_beam")
    assert abs(placed["across_error_mm"]) < 5
    assert placed["tipping_margin_m"] > 1.0
    assert not any(robot._touching("beam", f"{arm}_clamp") for arm in robot.arms)
    assert robot.belt_ready()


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


def test_bay_rejects_unplaced_stock():
    robot = DualBodyRobot(0, "bay")
    assert robot.model.neq == 0
    for name in ["beam", "beam_1", "beam_2", "beam_3"]:
        assert robot.model.joint("free_" + name).type[0] == mujoco.mjtJoint.mjJNT_FREE
        assert robot.model.body_gravcomp[robot.model.body(name).id] == 0
    with pytest.raises(DualBodyError, match="failed roof check"):
        robot._check_bay(4)


@pytest.mark.scenario
def test_four_roof_members_survive_the_next_lifts_and_tool_return():
    robot = DualBodyRobot(0, "bay")
    robot.demonstrate_bay()
    placed = [r["subject"] for r in robot.receipts if r["action"] == "set_roof_beam"]
    assert placed == ["beam", "beam_1", "beam_2", "beam_3"]
    assert robot.belt_ready()
    robot.hold(1.0)
    assert len(robot._check_bay(4)) == 4


def test_eave_hardware_starts_loose_in_passive_trays():
    robot = DualBodyRobot(0, "erect")
    m = robot.model
    assert not robot.fasteners
    for tag in ("00", "01", "10", "11"):
        for part in ("bolt", "nut"):
            name = part + tag
            assert m.joint(name).type[0] == mujoco.mjtJoint.mjJNT_FREE
            assert m.body_gravcomp[m.body(name).id] == 0
            assert abs(robot.pose(name)[0][0] - robot.pose("tray" + tag)[0][0]) < 0.001
        assert abs(robot.data.joint("travel" + tag).qpos[0]) < 0.001
        assert m.joint("travel" + tag).id not in m.actuator_trnid[:, 0]


@pytest.mark.scenario
def test_forklift_fasten_and_withdraw():
    robot = DualBodyRobot(0, "erect")
    robot.demonstrate_roof(0)
    fastened = [row for row in robot.receipts if row["action"] == "fasten"]
    assert {row["subject"] for row in fastened} == {"bolt00", "bolt01", "bolt10", "bolt11"}
    assert robot.belt_ready()
    for row in fastened:
        assert row["evidence"]["travel_mm"] > 100
        assert robot._touching(row["subject"], "beam")
        assert robot._touching(row["evidence"]["nut"], "base" + row["subject"][-2:])


@pytest.mark.scenario
def test_reacquire_missed_bolt_without_reset():
    robot = DualBodyRobot(0, "manual")
    robot.miss_first = True
    robot.demonstrate_roof(0)
    assert [e["subject"] for e in robot.receipts if e["action"] == "missed_grip"] == ["bolt0"]
    assert [
        (e["subject"], e["evidence"]["attempt"])
        for e in robot.receipts
        if e["action"] == "lift_bolt"
    ] == [("bolt1", 1), ("bolt0", 2)]
    for i in range(2):
        assert robot._touching(f"bolt{i}", "beam")
        assert robot._touching(f"nut{i}", f"bin{i}")
    assert robot.belt_ready()
