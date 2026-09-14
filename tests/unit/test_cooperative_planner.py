from types import SimpleNamespace

import pytest

from workshop.planning.cooperative import CooperativePlanner
from workshop.skills.api import SkillError
from workshop.world.models import ToolState, WorkspaceState


def tool(tool_id, *, staged=None, held=False, speed=0.0, size=10.0):
    return ToolState(
        id=tool_id,
        kind="wrench_metric",
        size_label=f"{size:g} mm",
        size_mm=size,
        home_holder=f"holder_{tool_id}",
        position=(0.0, 0.0, 0.0),
        yaw=0.0,
        speed=speed,
        stored=False,
        held=held,
        staged=staged,
    )


class FakeWorkshop:
    """The semantic surface the planner uses, with jobs recorded instead of simulated."""

    def __init__(self, tools, *, owners, reach, arm_states=None, held=None, bound=100):
        self.tools = list(tools)
        self.reach = reach
        self.arm_states = arm_states or {"arm1": "working", "arm2": "working"}
        self.held = held or {"arm1": None, "arm2": None}
        self.pad = {"pad_left": None, "pad_right": None}
        self.adapter = SimpleNamespace(owning_arm_id=lambda tool_id: owners[tool_id])
        self.manifest = SimpleNamespace(
            action_bound=bound,
            arm=lambda arm_id: SimpleNamespace(deployable=arm_id == "arm2"),
        )
        self.receipts = [SimpleNamespace(simulation_time=4.0)]
        self.calls = []
        self.failing = set()  # tools whose placement is blocked

    def observe(self, commit=True):
        return WorkspaceState(
            seed=0,
            simulation_time=0.0,
            tools=tuple(self.tools),
            held=dict(self.held),
            arm_states=dict(self.arm_states),
            pad=dict(self.pad),
        )

    def can_reach(self, tool_id, arm_id):
        return arm_id in self.reach[tool_id]

    def _job(self, *call, fail=False):
        self.calls.append(call)
        yield True
        if fail:
            raise RuntimeError(f"{call[1]} is blocked")

    def is_blocker(self, error):
        return isinstance(error, RuntimeError)

    def blocker_task(self, arm_id, error, tools=()):
        self.calls.append(("blocker", arm_id, *tools))
        yield True
        return None

    def pick_task(self, tool_id, arm_id):
        return self._job("pick", tool_id, arm_id)

    def place_task(self, tool_id, holder_id):
        return self._job("place", tool_id, holder_id, fail=tool_id in self.failing)

    def stage_task(self, tool_id, spot_id):
        return self._job("stage", tool_id, spot_id)

    def deploy_arm_task(self, arm_id):
        return self._job("deploy", arm_id)

    def stow_arm_task(self, arm_id):
        return self._job("stow", arm_id)

    def set_aside_task(self, tool_id):
        return self._job("set_aside", tool_id)


def drain(task):
    for _ in task:
        pass


def test_an_arm_collects_its_staged_tool_before_its_direct_work():
    workshop = FakeWorkshop(
        [tool("near", size=8), tool("staged", staged="pad_left", size=19)],
        owners={"near": "arm1", "staged": "arm1"},
        reach={"near": {"arm1"}, "staged": {"arm1", "arm2"}},
    )
    drain(CooperativePlanner(workshop).next_task("arm1"))
    assert workshop.calls[0] == ("pick", "staged", "arm1")


def test_a_tool_its_owner_cannot_reach_is_staged_by_the_other_arm_and_logged():
    workshop = FakeWorkshop([tool("far")], owners={"far": "arm2"}, reach={"far": {"arm1"}})
    planner = CooperativePlanner(workshop)
    assert planner.next_task("arm2") is None
    drain(planner.next_task("arm1"))
    assert workshop.calls == [("pick", "far", "arm1"), ("stage", "far", "pad_left")]
    assert planner.handoffs[0]["staged_by"] == "arm1"
    assert planner.handoffs[0]["stored_at"] is None

    workshop.tools = [tool("far", staged="pad_left")]
    workshop.reach["far"] = {"arm1", "arm2"}
    drain(planner.next_task("arm2"))
    assert planner.handoffs[0]["collected_by"] == "arm2"
    assert planner.handoffs[0]["stored_at"] == 4.0


def test_claimed_tools_and_reserved_spots_are_invisible_to_the_next_job():
    workshop = FakeWorkshop(
        [tool("far_a", size=8), tool("far_b", size=9)],
        owners={"far_a": "arm2", "far_b": "arm2"},
        reach={"far_a": {"arm1"}, "far_b": {"arm1"}},
    )
    planner = CooperativePlanner(workshop)
    first = planner.next_task("arm1")
    next(first)  # mid-job: far_a is claimed and pad_left reserved
    drain(planner.next_task("arm1"))
    assert ("stage", "far_b", "pad_right") in workshop.calls
    drain(first)
    assert planner.claims == {} and planner.reserved == {}


def test_a_held_tool_is_stored_by_its_owner_without_picking_again():
    workshop = FakeWorkshop(
        [tool("mine", held=True)],
        owners={"mine": "arm1"},
        reach={"mine": {"arm1"}},
        held={"arm1": "mine", "arm2": None},
    )
    drain(CooperativePlanner(workshop).next_task("arm1"))
    assert workshop.calls == [("place", "mine", "holder_mine")]


def test_the_stowed_arm_deploys_only_for_work_and_stows_when_the_bench_is_clear():
    idle = FakeWorkshop(
        [tool("near")],
        owners={"near": "arm1"},
        reach={"near": {"arm1"}},
        arm_states={"arm1": "working", "arm2": "stowed"},
    )
    assert CooperativePlanner(idle).next_task("arm2") is None

    busy = FakeWorkshop(
        [tool("sae")],
        owners={"sae": "arm2"},
        reach={"sae": {"arm2"}},
        arm_states={"arm1": "working", "arm2": "stowed"},
    )
    drain(CooperativePlanner(busy).next_task("arm2"))
    assert busy.calls == [("deploy", "arm2")]

    clear = FakeWorkshop([], owners={}, reach={})
    drain(CooperativePlanner(clear).next_task("arm2"))
    assert clear.calls == [("stow", "arm2")]
    assert CooperativePlanner(clear).next_task("arm1") is None


def test_the_action_bound_stops_the_planner():
    workshop = FakeWorkshop(
        [tool("near")], owners={"near": "arm1"}, reach={"near": {"arm1"}}, bound=1
    )
    with pytest.raises(SkillError, match="action execution bound"):
        CooperativePlanner(workshop).next_task("arm1")


def test_a_blocked_job_is_retried_then_set_aside_while_other_work_continues():
    workshop = FakeWorkshop(
        [tool("stuck", size=8), tool("fine", size=9)],
        owners={"stuck": "arm1", "fine": "arm1"},
        reach={"stuck": {"arm1"}, "fine": {"arm1"}},
    )
    workshop.failing = {"stuck"}
    planner = CooperativePlanner(workshop)
    for _ in range(3):
        drain(planner.next_task("arm1"))  # the smaller tool first; each attempt is blocked
    assert [call for call in workshop.calls if call[0] == "blocker"] == [
        ("blocker", "arm1", "stuck")
    ] * 3
    assert planner.abandoned == {"stuck"} and planner.claims == {}
    drain(planner.next_task("arm1"))
    assert workshop.calls[-2:] == [("pick", "fine", "arm1"), ("place", "fine", "holder_fine")]


def test_errors_that_are_not_blockers_still_end_the_run():
    workshop = FakeWorkshop([tool("stuck")], owners={"stuck": "arm1"}, reach={"stuck": {"arm1"}})
    workshop.failing = {"stuck"}
    workshop.is_blocker = lambda error: False
    with pytest.raises(RuntimeError, match="stuck is blocked"):
        drain(CooperativePlanner(workshop).next_task("arm1"))


def test_an_arm_holding_a_set_aside_tool_puts_it_down_instead_of_retrying():
    """Seed 7: a held wrench whose peg approach kept failing was retried until the run ended."""
    workshop = FakeWorkshop(
        [tool("stuck", held=True)],
        owners={"stuck": "arm1"},
        reach={"stuck": {"arm1"}},
        held={"arm1": "stuck", "arm2": None},
    )
    planner = CooperativePlanner(workshop)
    planner.abandoned.add("stuck")
    drain(planner.next_task("arm1"))
    assert workshop.calls == [("set_aside", "stuck")]
