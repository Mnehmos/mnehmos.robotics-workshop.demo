import pytest

from workshop.robotics.adapter import MujocoAdapter
from workshop.skills.api import SkillError, Workshop


@pytest.fixture(scope="module")
def staged():
    """Seed 7: arm 1 stages an arm-2 tool it can reach, then picks up a second one."""
    adapter = MujocoAdapter(7, scene="002")
    workshop = Workshop(adapter)
    handoff = [
        tool.id
        for tool in adapter.manifest.tools
        if adapter.owning_arm_id(tool.id) == "arm2" and adapter.can_pick(tool.id, "arm1")
    ]
    assert len(handoff) >= 2, "seed 7 spawns handoff tools in arm 1's region"
    first, second = handoff[:2]
    adapter.run_task(workshop.pick_task(first, "arm1"))
    adapter.run_task(workshop.stage_task(first, "pad_left"))
    return adapter, workshop, first, second


def test_a_staged_tool_rests_verified_on_its_spot(staged):
    adapter, workshop, first, _ = staged
    assert adapter.verify_staged(first, "pad_left")
    state = workshop.observe(commit=False)
    assert state.pad["pad_left"] == first
    assert state.pad["pad_right"] is None
    assert workshop.receipts[-1].action == "stage"


def test_a_staged_tool_is_never_stored(staged):
    _, workshop, first, _ = staged
    tool = next(tool for tool in workshop.observe(commit=False).tools if tool.id == first)
    assert tool.staged == "pad_left"
    assert not tool.stored
    assert not workshop.verify_complete()


def test_staging_requires_a_held_tool_and_a_free_known_spot(staged):
    adapter, workshop, first, second = staged
    with pytest.raises(SkillError, match="not holding"):
        adapter.run_task(workshop.stage_task(second, "pad_right"))
    adapter.run_task(workshop.pick_task(second, "arm1"))
    with pytest.raises(SkillError, match="occupied"):
        adapter.run_task(workshop.stage_task(second, "pad_left"))
    with pytest.raises(SkillError, match="Unknown staging spot"):
        adapter.run_task(workshop.stage_task(second, "pad_middle"))
    assert adapter.verify_staged(first, "pad_left")
