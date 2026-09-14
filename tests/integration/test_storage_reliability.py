import math

import numpy as np
import pytest

from workshop.robotics.adapter import MotionError, MujocoAdapter


@pytest.fixture(scope="module")
def adapter():
    return MujocoAdapter(7, scene="002")


def test_aimed_seed_solves_hover_poses_behind_and_beside_arm_one(adapter):
    adapter.reset(7)
    for point in ((-0.3103, -0.101, 0.24), (-0.3536, 0.0764, 0.24), (-0.37, -0.02, 0.24)):
        solution = adapter.solve_ik(point, 0.0, "arm1")
        assert np.isfinite(solution).all()


def test_wrist_yaw_keeps_the_first_solution_and_falls_back_to_the_opposite_yaw(
    adapter, monkeypatch
):
    arm = adapter.arms["arm1"]
    waypoints = ([0.4, 0.0, 0.24],)
    monkeypatch.setattr(adapter, "solve_ik", lambda *args, **kwargs: np.zeros(7))
    assert adapter._reachable_yaw(arm, waypoints, (0.3, 0.3 + math.pi)) == 0.3

    def only_opposite(point, yaw, arm_id, *args, **kwargs):
        if yaw < 1.0:
            raise MotionError("No legal IK solution")
        return np.zeros(7)

    monkeypatch.setattr(adapter, "solve_ik", only_opposite)
    assert adapter._reachable_yaw(arm, waypoints, (0.3, 0.3 + math.pi)) == 0.3 + math.pi


def test_verification_waits_for_a_settling_tool_but_not_forever(adapter, monkeypatch):
    steps_per_check = math.ceil(0.05 / adapter.model.opt.timestep)
    answers = iter([False, False, True])
    monkeypatch.setattr(adapter, "verify_tool_location", lambda tool_id: next(answers))
    assert sum(1 for _ in adapter._await_verified_task("wrench_m10")) == 2 * steps_per_check

    monkeypatch.setattr(adapter, "verify_tool_location", lambda tool_id: False)
    assert sum(1 for _ in adapter._await_verified_task("wrench_m10", 1.5)) == 30 * steps_per_check
