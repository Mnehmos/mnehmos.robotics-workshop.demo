"""A deterministic baseline that re-observes the world after every physical action.

Deployable arms stow/deploy as physical, verified semantic actions. In clutter mode the
planner sifts: it only picks accessible tools and parks blockers on the reserved strip
first. Everything remains a proposal-to-skills loop — no joint arrays, no planning
against unobserved state.
"""

from collections.abc import Callable

from workshop.skills.api import Receipt, SkillError, Workshop


class CleanupPlanner:
    def __init__(self, workshop: Workshop):
        self.workshop = workshop

    def _arm(self, tool) -> str:
        return self.workshop.adapter.owning_arm_id(tool.id)

    def _pending_arms(self, state) -> dict[str, list]:
        pending: dict[str, list] = {}
        for tool in state.misplaced_wrenches:
            pending.setdefault(self._arm(tool), []).append(tool)
        return pending

    def run(self, on_action: Callable[[Receipt], None] | None = None) -> bool:
        bound = self.workshop.manifest.action_bound
        for _ in range(bound):
            state = self.workshop.observe()
            pending = self._pending_arms(state)

            # Deploy any stowed arm that owns work; stow at the verified end of a run.
            for arm in self.workshop.manifest.arms:
                if arm.deployable and state.arm_states.get(arm.id) == "stowed":
                    if pending.get(arm.id):
                        receipt = self.workshop.deploy_arm(arm.id)
                        if on_action:
                            on_action(receipt)
                        state = self.workshop.observe()
                        pending = self._pending_arms(state)

            held = {arm: tool for arm, tool in state.held.items() if tool}
            if held:
                arm_id, tool_id = next(iter(held.items()))
                receipt = self.workshop.place(tool_id, self.workshop._tool(tool_id).home_holder)
                if on_action:
                    on_action(receipt)
                continue

            misplaced = state.misplaced_wrenches
            if not misplaced:
                if not self.workshop.verify_complete():
                    raise SkillError(
                        "No misplaced tools remain but the world did not pass verification."
                    )
                for arm in self.workshop.manifest.arms:
                    if (
                        arm.deployable
                        and self.workshop.observe().arm_states.get(arm.id) == "working"
                    ):
                        receipt = self.workshop.stow_arm(arm.id)
                        if on_action:
                            on_action(receipt)
                return True

            # Prefer accessible tools; park blockers of the next target first (clutter).
            target = min(
                (tool for tool in misplaced if not tool.blocked_by),
                key=lambda tool: (tool.size_mm, tool.id),
                default=None,
            )
            if target is None:
                target = min(misplaced, key=lambda tool: (tool.size_mm, tool.id))
                blocker_id = min(target.blocked_by, key=lambda b: (b,))
                blocker_state = next(t for t in state.tools if t.id == blocker_id)
                if blocker_state.held or blocker_state.stored:
                    raise SkillError(
                        f"Blocked target {target.id} has an unparkable blocker {blocker_id}."
                    )
                receipt = self.workshop.pick(blocker_id)
                if on_action:
                    on_action(receipt)
                receipt = self.workshop.park(blocker_id)
                if on_action:
                    on_action(receipt)
                continue

            receipt = self.workshop.pick(target.id)
            if on_action:
                on_action(receipt)
        raise SkillError(f"Cleanup exceeded its {bound}-action execution bound.")
