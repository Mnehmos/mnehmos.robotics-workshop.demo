import pytest

from workshop.robotics.adapter import MujocoAdapter
from workshop.runner import Run


def test_display_observation_never_changes_grasp_bookkeeping():
    adapter = MujocoAdapter(7)
    arm = adapter.arms["arm1"]
    arm.held_tool = "wrench_8"  # claimed as held, but no finger touches it

    state = adapter.observe(commit=False)
    assert state.held["arm1"] is None
    assert arm.held_tool == "wrench_8"

    adapter.observe()
    assert arm.held_tool is None


@pytest.mark.scenario
def test_seed_8_completes_while_a_display_polls_every_step():
    """Regression: the viewer sidebar's observe() dropped a held wrench mid-transfer."""
    adapter = MujocoAdapter(8)
    adapter.on_step = lambda: adapter.observe(commit=False)
    run = Run(adapter)
    assert run.execute(), run.error
    assert adapter.observe().stored_count == 6
