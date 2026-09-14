import math

import mujoco
import numpy as np
import pytest

from workshop.robotics.adapter import MujocoAdapter


def crowded(seed=7, tool="wrench_m8", obstacle="socket_m10"):
    """Put a socket exactly where the default grip's finger lands beside a wrench (setup only)."""
    adapter = MujocoAdapter(seed, scene="002")
    (x, y, z), yaw = adapter.tool_pose(tool)
    across = np.array([-math.sin(yaw), math.cos(yaw)])  # the fingers close across the handle
    qpos = adapter.data.joint(f"free_{obstacle}").qpos
    qpos[:2] = np.array([x, y]) + across * 0.045
    qpos[2] = adapter.tool_pose(obstacle)[0][2]
    qpos[3:] = [1, 0, 0, 0]
    mujoco.mj_forward(adapter.model, adapter.data)
    adapter.settle(0.5, notify=False)
    return adapter, tool


@pytest.fixture(scope="module")
def blocked():
    return crowded()


def test_the_default_grip_beside_an_obstacle_is_recognized_as_blocked(blocked):
    adapter, tool = blocked
    arm = adapter.arms["arm1"]
    position, yaw = adapter.tool_pose(tool)
    base_yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
    reasons = [adapter._grasp_blocker(arm, tool, position, base_yaw + f) for f in (0.0, math.pi)]
    assert all(reason and "socket_m10" in reason for reason in reasons)


def test_an_alternative_grip_picks_the_crowded_wrench(blocked):
    adapter, tool = blocked
    adapter.pick(tool, "arm1")
    assert adapter.arms["arm1"].held_tool == tool
    assert adapter.tool_pose(tool)[0][2] > 0.17


def test_a_grip_that_physically_failed_is_not_tried_again_at_the_same_pose():
    adapter, tool = crowded()
    arm = adapter.arms["arm1"]
    position, yaw = adapter.tool_pose(tool)
    base_yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
    first = next(
        (o, t, p, y)
        for o, t, p, y in adapter._grasp_candidates(tool, position, base_yaw)
        if adapter._grasp_blocker(arm, tool, p, y) is None
    )
    key = (round(first[0], 3), round(first[1], 4), 0.0)
    adapter._blocked_grasps[tool] = {"pose": adapter._pose_key(tool), "tried": {key}}
    adapter.pick(tool, "arm1")
    assert adapter.arms["arm1"].held_tool == tool
    memory = adapter._blocked_grasps[tool]
    assert key in memory["tried"]  # still remembered; the pick used a different grip
