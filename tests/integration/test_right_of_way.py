import pytest

from workshop.robotics.adapter import MujocoAdapter


@pytest.fixture(scope="module")
def adapter():
    return MujocoAdapter(7, scene="002")


def timeline_jobs(adapter, lengths):
    """Jobs that only yield, recording the physics step at which each starts and ends."""
    events = {}

    def job(arm_id, steps):
        events[(arm_id, "start")] = adapter._step_count
        for _ in range(steps):
            yield True
        events[(arm_id, "end")] = adapter._step_count

    tasks = {arm_id: job(arm_id, steps) for arm_id, steps in lengths.items()}
    return events, lambda arm_id: tasks.pop(arm_id, None)


def test_the_withdrawn_arm_waits_until_the_other_arms_job_ends(adapter):
    """Seed 0: six identical deadlocks, because both arms were handed the same jobs again."""
    adapter.reset(7)
    safety = adapter.awareness
    events, next_task = timeline_jobs(adapter, {"arm1": 5, "arm2": 60})
    safety.grant_right_of_way(winner="arm2", loser="arm1")
    adapter.run_concurrent(["arm1", "arm2"], next_task)
    assert events[("arm1", "start")] >= events[("arm2", "end")]
    assert safety.right_of_way == {}
    episode = next(e for e in safety.episodes if e["cause"] == "right of way to arm2")
    assert episode["arm"] == "arm1" and episode["outcome"] == "winner finished"


def test_an_idle_winner_releases_the_waiting_arm(adapter):
    adapter.reset(7)
    safety = adapter.awareness
    events, next_task = timeline_jobs(adapter, {"arm1": 5})
    safety.grant_right_of_way(winner="arm2", loser="arm1")  # arm2 has no work at all
    adapter.run_concurrent(["arm1", "arm2"], next_task)
    assert ("arm1", "end") in events
    assert safety.right_of_way == {}


def test_right_of_way_times_out_rather_than_waiting_forever(adapter):
    adapter.reset(7)
    safety = adapter.awareness
    safety.grant_right_of_way(winner="arm2", loser="arm1")
    safety._right_of_way_since["arm1"] = float(adapter.data.time) - 31.0
    events, next_task = timeline_jobs(adapter, {"arm1": 5, "arm2": 400})
    adapter.run_concurrent(["arm1", "arm2"], next_task)
    assert events[("arm1", "start")] < events[("arm2", "end")]  # did not wait for arm2
