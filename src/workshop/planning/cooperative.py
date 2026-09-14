"""Cooperative multi-arm cleanup: both arms work at the same time and hand tools over.

One worker per arm. Whenever an arm is free, its worker re-observes the world (committing
only that arm's grasp state) and chooses, in order: collect a tool staged for it on the
handoff pad; store one of its own tools that it can reach; or stage, on a free pad spot, a
tool the other arm must store but cannot reach. Tools and spots are claimed by one arm at a
time. The adapter's stepping loop advances both arms' tasks in the same physics steps; with
``serial=True`` at most one arm is mid-task (the one-at-a-time baseline).
"""

from collections.abc import Callable, Iterator

from workshop.skills.api import Receipt, SkillError, Workshop
from workshop.world.models import ToolState, WorkspaceState

MAX_TOOL_ATTEMPTS = 3  # blocked jobs per tool before it is set aside for the rest of the run
MAX_RUN_BLOCKERS = 12  # blocked jobs per run before the run stops honestly


class CooperativePlanner:
    def __init__(self, workshop: Workshop, *, serial: bool = False):
        self.workshop = workshop
        self.serial = serial
        self.claims: dict[str, str] = {}
        self.reserved: dict[str, str] = {}
        self.handoffs: list[dict] = []
        self.actions = 0
        self.failures: dict[str, int] = {}
        self.abandoned: set[str] = set()
        self.blockers = 0

    def _storing_arm(self, tool_id: str) -> str:
        return self.workshop.adapter.owning_arm_id(tool_id)

    def _count(self, actions: int) -> None:
        bound = self.workshop.manifest.action_bound
        if self.actions + actions > bound:
            raise SkillError(f"Cleanup exceeded its {bound}-action execution bound.")
        self.actions += actions

    def _stamp(self) -> float:
        return self.workshop.receipts[-1].simulation_time

    def _store(self, arm_id: str, tool: ToolState, *, pick: bool) -> Iterator[bool]:
        """Pick (unless already held) and store one claimed tool."""
        self.claims[tool.id] = arm_id
        try:
            if pick:
                yield from self.workshop.pick_task(tool.id, arm_id)
            yield from self.workshop.place_task(tool.id, tool.home_holder)
            for event in self.handoffs:
                if event["tool_id"] == tool.id and event["stored_at"] is None:
                    event.update(collected_by=arm_id, stored_at=self._stamp())
        finally:
            self.claims.pop(tool.id, None)

    def _stage(self, arm_id: str, tool: ToolState, spot_id: str, *, pick=True) -> Iterator[bool]:
        """Carry a tool the other arm cannot reach to a reserved pad spot."""
        self.claims[tool.id] = arm_id
        self.reserved[spot_id] = arm_id
        try:
            if pick:
                yield from self.workshop.pick_task(tool.id, arm_id)
            yield from self.workshop.stage_task(tool.id, spot_id)
            self.handoffs.append(
                {
                    "tool_id": tool.id,
                    "staged_by": arm_id,
                    "spot_id": spot_id,
                    "staged_at": self._stamp(),
                    "collected_by": None,
                    "stored_at": None,
                }
            )
        finally:
            self.claims.pop(tool.id, None)
            self.reserved.pop(spot_id, None)

    def _guarded(self, arm_id: str, job: Iterator[bool], tools: list[str]) -> Iterator[bool]:
        """Run a job; a blocker withdraws only this arm and re-queues the work.

        A single failed placement used to end the whole run while the other arm could keep
        working and the tool could be tried again. Each tool gets MAX_TOOL_ATTEMPTS, then
        is set aside so the rest of the cleanup still happens; the final verification
        still names every tool left over.
        """
        try:
            yield from job
        except Exception as error:
            if not self.workshop.is_blocker(error):
                raise
            self.blockers += 1
            if self.blockers > MAX_RUN_BLOCKERS:
                raise SkillError(
                    f"Cleanup hit more than {MAX_RUN_BLOCKERS} blocked jobs; last: {error}"
                ) from error
            incident = yield from self.workshop.blocker_task(arm_id, error, tools)
            for tool_id in tools:
                self.failures[tool_id] = self.failures.get(tool_id, 0) + 1
                if self.failures[tool_id] >= MAX_TOOL_ATTEMPTS:
                    self.abandoned.add(tool_id)
                    if incident is not None:
                        incident.reason = (
                            f"{tool_id} set aside after {MAX_TOOL_ATTEMPTS} blocked attempts"
                        )

    def next_task(self, arm_id: str) -> Iterator[bool] | None:
        """The arm's next job from a fresh observation, or None when it has nothing to do."""
        workshop = self.workshop
        state: WorkspaceState = workshop.observe(commit=arm_id)
        misplaced = [
            tool
            for tool in state.misplaced_tools
            if tool.id not in self.claims and tool.id not in self.abandoned
        ]
        mine = [tool for tool in misplaced if self._storing_arm(tool.id) == arm_id]
        theirs = [tool for tool in misplaced if self._storing_arm(tool.id) != arm_id]

        def settled(tool: ToolState) -> bool:
            return not tool.held and tool.speed < 0.02

        def needs_me(tool: ToolState) -> bool:
            storing = self._storing_arm(tool.id)
            return (
                not tool.staged
                and not workshop.can_reach(tool.id, storing)
                and workshop.can_reach(tool.id, arm_id)
            )

        arm_state = state.arm_states.get(arm_id)
        if arm_state == "stowed":
            if mine or any(needs_me(tool) for tool in theirs):
                self._count(1)
                return self._guarded(arm_id, workshop.deploy_arm_task(arm_id), [])
            return None
        if arm_state != "working":
            return None
        held = state.held.get(arm_id)
        if held:
            tool = next(tool for tool in state.tools if tool.id == held)
            if held in self.abandoned:
                # Retrying a held tool's failing placement looped until the blocker bound
                # ended the run (wrench_m12, seed 7): put it down and free the arm.
                self._count(1)
                return self._guarded(arm_id, workshop.set_aside_task(held), [])
            if self._storing_arm(held) == arm_id:
                self._count(1)
                return self._guarded(arm_id, self._store(arm_id, tool, pick=False), [held])
            free = [
                spot
                for spot, occupied in state.pad.items()
                if occupied is None and spot not in self.reserved
            ]
            if free:
                self._count(1)
                return self._guarded(arm_id, self._stage(arm_id, tool, free[0], pick=False), [held])
            return None
        collect = [
            tool
            for tool in mine
            if tool.staged and settled(tool) and workshop.can_reach(tool.id, arm_id)
        ]
        if collect:
            self._count(2)
            chosen = min(collect, key=lambda t: (t.size_mm, t.id))
            return self._guarded(arm_id, self._store(arm_id, chosen, pick=True), [chosen.id])
        direct = [
            tool
            for tool in mine
            if not tool.staged and settled(tool) and workshop.can_reach(tool.id, arm_id)
        ]
        if direct:
            self._count(2)
            chosen = min(direct, key=lambda t: (t.size_mm, t.id))
            return self._guarded(arm_id, self._store(arm_id, chosen, pick=True), [chosen.id])
        free = [
            spot for spot, tool in state.pad.items() if tool is None and spot not in self.reserved
        ]
        if free:
            stage = [tool for tool in theirs if settled(tool) and needs_me(tool)]
            if stage:
                self._count(2)
                chosen = min(stage, key=lambda t: (t.size_mm, t.id))
                return self._guarded(arm_id, self._stage(arm_id, chosen, free[0]), [chosen.id])
        spec = workshop.manifest.arm(arm_id)
        if spec.deployable and not state.misplaced_tools and not any(state.held.values()):
            self._count(1)
            return self._guarded(arm_id, workshop.stow_arm_task(arm_id), [])
        return None

    def run(self, on_action: Callable[[Receipt], None] | None = None) -> bool:
        self.workshop.on_receipt = on_action
        arm_ids = [arm.id for arm in self.workshop.manifest.arms]
        adapter = self.workshop.adapter
        for _ in range(3):
            adapter.run_concurrent(arm_ids, self.next_task, serial=self.serial)
            if self.workshop.verify_complete():
                return True
            # A stored tool can fail one verification sample while it still sways; let the
            # bench settle and look again before declaring anything left over.
            adapter.settle(1.0)
            if self.workshop.verify_complete():
                return True
        left = [tool.id for tool in self.workshop.observe(commit=False).misplaced_tools]
        set_aside = sorted(tool for tool in left if tool in self.abandoned)
        raise SkillError(
            f"Every arm is idle but {len(left)} tools are not stored: {', '.join(left[:8])}"
            + (f" (set aside after repeated blockers: {', '.join(set_aside)})" if set_aside else "")
        )
