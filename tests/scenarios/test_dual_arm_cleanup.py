import pytest

from workshop.robotics.adapter import MujocoAdapter
from workshop.runner import Run


def cleanup(seed: int, *, serial: bool = False) -> tuple[MujocoAdapter, Run]:
    adapter = MujocoAdapter(seed, scene="002")
    run = Run(adapter, serial=serial)
    assert run.execute(), run.error
    return adapter, run


@pytest.mark.scenario
@pytest.mark.parametrize("seed", [0, 1, 7])
def test_both_arms_clear_the_workshop_together_with_handoffs(seed):
    adapter, run = cleanup(seed)
    assert run.workshop.observe(commit=False).stored_count == 37
    assert len(run.handoffs) >= 8
    assert all(event["stored_at"] is not None for event in run.handoffs)
    assert run.simultaneity_ratio() >= 0.40
    assert adapter.arm_states()["arm2"] == "stowed"  # the deployable arm stows when done
    adapter.settle(1.0)
    assert run.workshop.verify_complete(), "Tools must stay stored after both arms let go."


@pytest.mark.scenario
def test_simultaneous_motion_beats_one_arm_at_a_time():
    together, _ = cleanup(7)
    serial, serial_run = cleanup(7, serial=True)
    assert serial_run.simultaneity_ratio() == 0.0
    assert together.data.time <= 0.70 * serial.data.time
