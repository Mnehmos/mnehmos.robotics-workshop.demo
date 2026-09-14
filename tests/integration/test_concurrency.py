import numpy as np
import pytest

from workshop.robotics.adapter import MotionError, MujocoAdapter


@pytest.fixture(scope="module")
def adapter():
    return MujocoAdapter(7, scene="002")


def run_once(tasks):
    """A next_task callback that hands each arm its task once, then reports it idle."""
    return lambda arm_id: tasks.pop(arm_id, None)


def test_two_arm_tasks_advance_in_the_same_physics_steps(adapter):
    adapter.reset(7)
    adapter.deploy_arm("arm2")
    tasks = {
        "arm1": adapter.move_task([0.40, 0.10, 0.30], 0.0, arm_id="arm1"),
        "arm2": adapter.move_task([1.05, -0.10, 0.30], 0.0, arm_id="arm2"),
    }
    adapter.run_concurrent(["arm1", "arm2"], run_once(tasks))
    spans = adapter.motion_intervals()
    first, second = spans["arm1"][-1], spans["arm2"][-1]
    assert min(first[1], second[1]) - max(first[0], second[0]) > 0.3


def test_the_shared_zone_lease_holds_the_other_arm_still(adapter):
    adapter.reset(7)
    adapter.deploy_arm("arm2")
    arm1 = adapter.arms["arm1"]
    adapter.zone_holder = "arm2"
    before = adapter.data.ctrl[arm1.ctrl].copy()
    task = adapter.move_task([0.70, 0.10, 0.30], 0.0, arm_id="arm1")
    for _ in range(50):
        next(task)
        adapter._step()
    np.testing.assert_array_equal(adapter.data.ctrl[arm1.ctrl], before)
    adapter.zone_holder = None
    adapter.run_task(task)
    assert adapter.zone_holder in (None, "arm1")


def test_observing_for_one_arm_never_changes_the_other_arms_grasp(adapter):
    adapter.reset(7)
    adapter.arms["arm2"].held_tool = "wrench_sae_quarter"  # claimed, not touched
    adapter.observe(commit="arm1")
    assert adapter.arms["arm2"].held_tool == "wrench_sae_quarter"
    adapter.observe(commit="arm2")
    assert adapter.arms["arm2"].held_tool is None


def test_a_failing_task_stops_both_arms_where_they_are(adapter):
    adapter.reset(7)

    def failing():
        yield True
        raise MotionError("forced failure")

    def endless():
        while True:
            yield True

    tasks = {"arm1": endless(), "arm2": failing()}
    with pytest.raises(MotionError, match="forced failure"):
        adapter.run_concurrent(["arm1", "arm2"], run_once(tasks))
    for arm in adapter.arms.values():
        np.testing.assert_array_equal(adapter.data.ctrl[arm.ctrl], adapter.data.qpos[arm.qpos])


def test_serial_mode_never_runs_two_tasks_at_once(adapter):
    adapter.reset(7)
    running = {"now": 0, "most": 0}

    def job():
        running["now"] += 1
        running["most"] = max(running["most"], running["now"])
        for _ in range(20):
            yield True
        running["now"] -= 1

    tasks = {"arm1": job(), "arm2": job()}
    adapter.run_concurrent(["arm1", "arm2"], run_once(tasks), serial=True)
    assert running["most"] == 1
