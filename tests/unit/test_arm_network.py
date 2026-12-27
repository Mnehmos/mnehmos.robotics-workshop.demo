import numpy as np
import pytest

from workshop.learning import network
from workshop.learning.goals import _random_rotation, fleet_arms, mount, workshop_arms
from workshop.learning.kinematics import MAX_STEP, forward, pose_error
from workshop.robotics.adapter import HOME, MujocoAdapter


def test_screw_tables_match_mujoco_kinematics_and_jacobian():
    import mujoco

    adapter = MujocoAdapter(7)
    arm = workshop_arms()["arm1"]
    q = np.array([0.4, -0.7, 0.3, -1.9, 0.5, 1.6, -0.2])
    adapter.data.qpos[adapter.arm_qpos] = q
    mujoco.mj_forward(adapter.model, adapter.data)
    base = adapter.data.body("link0").xpos
    jac = np.zeros((3, adapter.model.nv))
    mujoco.mj_jacSite(adapter.model, adapter.data, jac, None, adapter.site_id)
    position, _, linear, _ = forward(np, arm, q)
    table_base = arm["point"][0] * [1, 1, 0]
    assert np.allclose(position - table_base, adapter.tcp() - base, atol=1e-9)
    assert np.allclose(linear.T, jac[:, adapter.arm1.dofs], atol=1e-9)


@pytest.mark.parametrize("kind,follows_mount", [("screw", True), ("token", False)])
def test_only_the_screw_network_ignores_how_the_robot_is_mounted(kind, follows_mount):
    arm = workshop_arms()["arm1"]
    params = network.init(kind, 0, 32, 2)
    turn = _random_rotation(np.random.default_rng(3), 1)[0]
    shift = np.array([0.7, -0.4, 1.1])
    goal_p, goal_r, _, _ = forward(np, arm, HOME + 0.3)
    here, _, _ = network.step(np, params, arm, HOME, goal_p, goal_r)
    moved = mount(arm, shift, turn)
    there, _, _ = network.step(np, params, moved, HOME, turn @ goal_p + shift, turn @ goal_r)
    assert np.allclose(here, there, atol=1e-9) is follows_mount


def test_decisions_are_bounded_and_padding_joints_never_move():
    arms = fleet_arms(64, np.random.default_rng(1))
    params = network.init("screw", 1, 32, 2)
    q = np.zeros((64, 7))
    goal_p, goal_r, _, _ = forward(np, arms, q + 0.5)
    change, _, _ = network.step(np, params, arms, q, goal_p, goal_r)
    assert np.abs(change).max() <= MAX_STEP + 1e-12
    assert np.all(change[arms["mask"] == 0] == 0)
    assert (arms["mask"] == 0).any()


def test_pose_error_is_the_motion_that_reaches_the_goal():
    turn = _random_rotation(np.random.default_rng(5), 1)[0]
    error_p, error_r = pose_error(np, np.zeros(3), np.eye(3), np.ones(3), turn)
    angle = np.linalg.norm(error_r)
    assert np.allclose(error_p, 1)
    assert np.isclose(np.trace(turn), 1 + 2 * np.cos(angle))
    assert np.allclose(turn @ error_r, error_r)
