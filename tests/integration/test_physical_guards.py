import mujoco
import numpy as np
import pytest

from workshop.agent.proposals import execute_proposal
from workshop.robotics.adapter import Cancelled, MotionError, MujocoAdapter
from workshop.skills.api import SkillError, Workshop
from workshop.world.layout import SLOTS


@pytest.fixture(scope="module")
def adapter():
    return MujocoAdapter(7)


@pytest.fixture
def world(adapter):
    adapter.reset(7)
    return Workshop(adapter)


def test_scene_has_six_free_wrenches_and_no_welds(world):
    model = world.adapter.model
    assert np.count_nonzero(model.jnt_type == mujoco.mjtJoint.mjJNT_FREE) == 6
    assert not np.any(model.eq_type == mujoco.mjtEq.mjEQ_WELD)
    assert world.observe().stored_count == 0
    assert all(model.body(tool.id).mass > 0 for tool in world.observe().tools)


def test_invalid_or_stale_actions_do_not_advance_physics(world):
    before = world.adapter.data.qpos.copy()
    start_time = world.observe().simulation_time
    for action in (
        lambda: world.pick("wrench_99"),
        lambda: world.place("wrench_8", "slot_10"),
        lambda: world.place("wrench_8", "slot_8"),
        lambda: execute_proposal(
            world,
            {
                "action": "pick",
                "arguments": {"tool_id": "wrench_8"},
                "observed_at": start_time - 0.1,
            },
        ),
    ):
        with pytest.raises(SkillError):
            action()
    np.testing.assert_array_equal(before, world.adapter.data.qpos)
    assert world.observe().simulation_time == start_time


def test_wrong_slot_height_orientation_and_motion_cannot_report_storage(world):
    adapter = world.adapter
    qpos = adapter.data.joint("free_wrench_8").qpos
    qpos[:3] = SLOTS["slot_10"].position
    qpos[3:] = [1, 0, 0, 0]
    mujoco.mj_forward(adapter.model, adapter.data)
    assert not world.verify_tool_location("wrench_8")
    qpos[:3] = SLOTS["slot_8"].position
    adapter.settle(0.3)
    assert world.verify_tool_location("wrench_8")
    adapter.data.joint("free_wrench_8").qvel[0] = 0.1
    assert not world.verify_tool_location("wrench_8")
    adapter.data.joint("free_wrench_8").qvel[:] = 0
    qpos[3:] = [0, 1, 0, 0]
    mujoco.mj_forward(adapter.model, adapter.data)
    assert not world.verify_tool_location("wrench_8")
    qpos[3:] = [1, 0, 0, 0]
    qpos[2] += 0.02
    mujoco.mj_forward(adapter.model, adapter.data)
    assert not world.verify_tool_location("wrench_8")
    assert not world.verify_complete()


def test_unreachable_motion_rejected_before_execution(world):
    qpos = world.adapter.data.qpos.copy()
    with pytest.raises(MotionError, match="outside"):
        world.adapter.move([2, 0, 0.2], 0)
    np.testing.assert_array_equal(qpos, world.adapter.data.qpos)


def test_contact_guard_rejects_table_penetration(world):
    adapter = world.adapter
    adapter.scratch.qpos[:] = adapter.data.qpos
    adapter.scratch.qpos[adapter.arm_qpos] = adapter.solve_ik(np.array([0.4, 0, 0.008]), 0)
    mujoco.mj_forward(adapter.model, adapter.scratch)
    with pytest.raises(MotionError, match="collision"):
        adapter.assert_safe_contacts(adapter.scratch)


def test_cancel_stops_before_next_physics_step(world):
    adapter = world.adapter
    start_time = float(adapter.data.time)
    adapter.cancel_requested = True
    with pytest.raises(Cancelled):
        world.pick("wrench_8")
    assert adapter.data.time == start_time


def test_occupied_gripper_and_lost_grasp_use_physical_state(world):
    world.pick("wrench_8")
    assert world.observe().held_tool == "wrench_8"
    before = world.adapter.data.qpos.copy()
    with pytest.raises(SkillError, match="occupied"):
        world.pick("wrench_10")
    with pytest.raises(SkillError, match="belongs"):
        world.place("wrench_8", "slot_10")
    np.testing.assert_array_equal(before, world.adapter.data.qpos)
    # Emulate loss of the grasp, not a successful semantic placement.
    world.adapter.data.ctrl[7] = 255
    world.adapter.settle(0.4)
    assert world.observe().held_tool is None
    with pytest.raises(SkillError, match="not holding"):
        world.place("wrench_8", "slot_8")
    assert not world.verify_complete()
