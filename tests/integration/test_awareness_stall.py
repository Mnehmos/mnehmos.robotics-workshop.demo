import pytest

from workshop.robotics.adapter import MujocoAdapter
from workshop.robotics.awareness import Clearance, ClearanceBlocked, SafetyEvent


@pytest.fixture(scope="module")
def adapter():
    return MujocoAdapter(7, scene="002")


def test_an_arm_creeping_near_the_other_arm_escalates_to_a_recoverable_deadlock(adapter):
    """Seed 7 in the viewer: both arms slowed to a crawl beside each other and never recovered."""
    safety = adapter.awareness
    near_arm = Clearance(0.052, 0.05, 0.15, ("hand", "a2_hand"), "arm2")
    window = safety.policy.deadlock_seconds
    adapter.data.time = 10.0
    safety._check_stall("arm1", 0.01, near_arm, "hand / a2_hand")  # creeping, not stopped
    adapter.data.time = 10.0 + window - 0.1
    safety._check_stall("arm1", 0.02, near_arm, "left_finger / a2_link7")  # closest pair changed
    adapter.data.time = 10.0 + window + 0.1
    with pytest.raises(SafetyEvent) as raised:
        safety._check_stall("arm1", 0.01, near_arm, "hand / a2_hand")
    incident = raised.value.incident
    assert incident.kind == "deadlock" and incident.arms == ["arm1", "arm2"]
    assert safety.recoverable(incident)


def test_real_progress_resets_the_stall_clock(adapter):
    safety = adapter.awareness
    safety._blocked_since.clear()  # the module-scoped adapter is shared between tests
    near_arm = Clearance(0.06, 0.05, 0.15, ("hand", "a2_hand"), "arm2")
    adapter.data.time = 100.0
    safety._check_stall("arm1", 0.01, near_arm, "hand / a2_hand")
    adapter.data.time = 103.0
    safety._check_stall("arm1", 0.5, near_arm, "hand / a2_hand")  # moving again
    adapter.data.time = 106.0
    safety._check_stall("arm1", 0.01, near_arm, "hand / a2_hand")  # a fresh window starts here


def test_an_arm_blocked_by_the_environment_becomes_a_retryable_blocker(adapter):
    safety = adapter.awareness
    safety._blocked_since.clear()
    near_bench = Clearance(0.003, 0.002, 0.012, ("right_finger", "workbench"), None)
    adapter.data.time = 200.0
    safety._check_stall("arm1", 0.0, near_bench, "right_finger / workbench")
    adapter.data.time = 200.0 + safety.policy.deadlock_seconds + 0.1
    with pytest.raises(ClearanceBlocked) as raised:
        safety._check_stall("arm1", 0.0, near_bench, "right_finger / workbench")
    assert adapter.is_blocker(raised.value)
