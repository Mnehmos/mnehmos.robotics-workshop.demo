"""Narrow, validated semantic capabilities, independent of any simulator library.

Blocking actions serve single-arm scenes and external proposals. Task variants are
generators that advance one simulation step per iteration, so several arms can act at the
same time; they validate against an observation that commits only the acting arm's grasp
state, and report receipts through ``on_receipt`` when their physical outcome verifies.
"""

from collections.abc import Callable, Iterator
from dataclasses import dataclass
from typing import Protocol

from workshop.world.models import ToolState, WorkspaceState

Task = Iterator[bool]


class RobotAdapter(Protocol):
    def observe(self, *, commit: bool | str = True) -> WorkspaceState: ...
    def pick(self, tool_id: str) -> None: ...
    def place(self, tool_id: str, slot_id: str) -> None: ...
    def park(self, tool_id: str) -> None: ...
    def deploy_arm(self, arm_id: str) -> None: ...
    def stow_arm(self, arm_id: str) -> None: ...
    def pick_task(self, tool_id: str, arm_id: str | None = None) -> Task: ...
    def place_task(self, tool_id: str, holder_id: str) -> Task: ...
    def stage_task(self, tool_id: str, spot_id: str) -> Task: ...
    def verify_staged(self, tool_id: str, spot_id: str) -> bool: ...
    def deploy_task(self, arm_id: str) -> Task: ...
    def stow_task(self, arm_id: str) -> Task: ...
    def run_concurrent(self, arm_ids, next_task, *, serial: bool = False) -> None: ...
    def owning_arm_id(self, tool_id: str) -> str: ...
    def can_pick(self, tool_id: str, arm_id: str) -> bool: ...
    def is_blocker(self, error: BaseException) -> bool: ...
    def blocked_task(self, arm_id: str, cause: str, tools=()) -> Task: ...
    def set_aside_task(self, tool_id: str) -> Task: ...
    def workspace_box(self, arm_id: str): ...
    def verify_tool_location(self, tool_id: str) -> bool: ...
    def verify_complete(self) -> bool: ...


class SkillError(ValueError):
    """A semantic action was rejected before motion."""


@dataclass(frozen=True)
class Receipt:
    action: str
    tool_id: str
    verified: bool
    simulation_time: float
    arm_id: str = ""
    subject: str = ""

    def __post_init__(self) -> None:
        if not self.subject:
            object.__setattr__(self, "subject", self.tool_id or self.arm_id)


class Workshop:
    def __init__(self, adapter: RobotAdapter):
        self.adapter = adapter
        self.receipts: list[Receipt] = []
        self.on_receipt: Callable[[Receipt], None] | None = None

    @property
    def manifest(self):
        return self.adapter.manifest

    def observe(self, commit: bool | str = True) -> WorkspaceState:
        return self.adapter.observe(commit=commit)

    def get_workspace_state(self) -> WorkspaceState:
        return self.observe()

    def get_misplaced_tools(self) -> tuple[ToolState, ...]:
        return self.observe().misplaced_wrenches

    @staticmethod
    def _find(state: WorkspaceState, tool_id: str) -> ToolState:
        if not isinstance(tool_id, str):
            raise SkillError("tool_id must be a string.")
        tool = next((tool for tool in state.tools if tool.id == tool_id), None)
        if tool is None:
            raise SkillError(f"Unknown tool: {tool_id}")
        return tool

    def _tool(self, tool_id: str) -> ToolState:
        return self._find(self.observe(), tool_id)

    def _arm_ready(self, arm_id: str) -> None:
        state = self.observe().arm_states.get(arm_id, "working")
        if state != "working":
            raise SkillError(f"{arm_id} is {state}; deploy it before tasking it.")

    def _emit(self, receipt: Receipt) -> None:
        self.receipts.append(receipt)
        if self.on_receipt:
            self.on_receipt(receipt)

    def _check_pick(self, state: WorkspaceState, tool: ToolState, arm_id: str) -> None:
        if state.held.get(arm_id):
            raise SkillError("The gripper is occupied; place its current tool first.")
        if tool.stored:
            raise SkillError(f"{tool.id} is already in its holder.")
        if tool.held:
            raise SkillError(f"{tool.id} is already held by a gripper.")
        if tool.speed > 0.02:
            raise SkillError(f"{tool.id} is moving; observe again after it settles.")
        (x0, x1), (y0, y1), _ = self.adapter.workspace_box(arm_id)
        x, y, z = tool.position
        if not (x0 <= x <= x1 and y0 <= y <= y1 and -0.002 < z < 0.05):
            raise SkillError(f"{tool.id} is outside the pickup workspace of {arm_id}.")
        arm_state = state.arm_states.get(arm_id, "working")
        if arm_state != "working":
            raise SkillError(f"{arm_id} is {arm_state}; deploy it before tasking it.")

    # ---------------------------------------------------------- blocking actions

    def pick(self, tool_id: str) -> Receipt:
        tool = self._tool(tool_id)
        arm_id = self.adapter.owning_arm_id(tool_id)
        state = self.observe()
        if state.held.get(arm_id):
            raise SkillError("The gripper is occupied; place its current tool first.")
        if tool.stored:
            raise SkillError(f"{tool_id} is already in its holder.")
        if tool.speed > 0.02:
            raise SkillError(f"{tool_id} is moving; observe again after it settles.")
        (x0, x1), (y0, y1), _ = self.adapter.workspace_box(arm_id)
        x, y, z = tool.position
        if not (x0 <= x <= x1 and y0 <= y <= y1 and -0.002 < z < 0.05):
            raise SkillError(f"{tool_id} is outside the pickup workspace of {arm_id}.")
        self._arm_ready(arm_id)
        self.adapter.pick(tool_id)
        result = self.observe()
        if result.held.get(arm_id) != tool_id:
            raise SkillError("Adapter did not verify the grasp.")
        receipt = Receipt("pick", tool_id, True, result.simulation_time, arm_id=arm_id)
        self.receipts.append(receipt)
        return receipt

    def place(self, tool_id: str, slot_id: str) -> Receipt:
        tool = self._tool(tool_id)
        if slot_id != tool.home_holder:
            raise SkillError(f"{tool_id} belongs in {tool.home_holder}, not {slot_id}.")
        state = self.observe()
        holder_arm = next((arm for arm, held in state.held.items() if held == tool_id), None)
        if holder_arm is None:
            raise SkillError(f"The gripper is not holding {tool_id}.")
        self.adapter.place(tool_id, slot_id)
        if not self.adapter.verify_tool_location(tool_id):
            raise SkillError(f"Physical storage verification failed for {tool_id}.")
        receipt = Receipt("place", tool_id, True, self.observe().simulation_time, arm_id=holder_arm)
        self.receipts.append(receipt)
        return receipt

    def park(self, tool_id: str) -> Receipt:
        """Clutter sifting: set a blocking tool down on the reserved strip (never stored)."""
        self._tool(tool_id)
        state = self.observe()
        holder_arm = next((arm for arm, held in state.held.items() if held == tool_id), None)
        if holder_arm is None:
            raise SkillError(f"The gripper is not holding {tool_id}.")
        self.adapter.park(tool_id)
        receipt = Receipt("park", tool_id, True, self.observe().simulation_time, arm_id=holder_arm)
        self.receipts.append(receipt)
        return receipt

    def _check_deploy(self, state: WorkspaceState, arm_id: str) -> None:
        spec = next((arm for arm in self.manifest.arms if arm.id == arm_id), None)
        if spec is None:
            raise SkillError(f"Unknown arm: {arm_id}")
        if not spec.deployable:
            raise SkillError(f"{arm_id} is not deployable.")
        if state.arm_states.get(arm_id) != "stowed":
            raise SkillError(f"{arm_id} is not stowed.")

    def _check_stow(self, state: WorkspaceState, arm_id: str) -> None:
        spec = next((arm for arm in self.manifest.arms if arm.id == arm_id), None)
        if spec is None:
            raise SkillError(f"Unknown arm: {arm_id}")
        if not spec.deployable:
            raise SkillError(f"{arm_id} is not deployable.")
        if state.arm_states.get(arm_id) != "working":
            raise SkillError(f"{arm_id} is not in its working position.")
        if state.held.get(arm_id):
            raise SkillError(f"{arm_id} must be empty before stowing.")

    def deploy_arm(self, arm_id: str) -> Receipt:
        self._check_deploy(self.observe(), arm_id)
        self.adapter.deploy_arm(arm_id)
        if self.observe().arm_states.get(arm_id) != "working":
            raise SkillError(f"Physical deployment verification failed for {arm_id}.")
        receipt = Receipt(
            "deploy_arm", "", True, self.observe().simulation_time, arm_id=arm_id, subject=arm_id
        )
        self.receipts.append(receipt)
        return receipt

    def stow_arm(self, arm_id: str) -> Receipt:
        self._check_stow(self.observe(), arm_id)
        self.adapter.stow_arm(arm_id)
        if self.observe().arm_states.get(arm_id) != "stowed":
            raise SkillError(f"Physical stow verification failed for {arm_id}.")
        receipt = Receipt(
            "stow_arm", "", True, self.observe().simulation_time, arm_id=arm_id, subject=arm_id
        )
        self.receipts.append(receipt)
        return receipt

    # ------------------------------------------------------------- task actions

    def pick_task(self, tool_id: str, arm_id: str | None = None) -> Task:
        arm_id = arm_id or self.adapter.owning_arm_id(tool_id)
        state = self.observe(commit=arm_id)
        self._check_pick(state, self._find(state, tool_id), arm_id)
        yield from self.adapter.pick_task(tool_id, arm_id)
        result = self.observe(commit=arm_id)
        if result.held.get(arm_id) != tool_id:
            raise SkillError("Adapter did not verify the grasp.")
        self._emit(Receipt("pick", tool_id, True, result.simulation_time, arm_id=arm_id))

    def place_task(self, tool_id: str, slot_id: str) -> Task:
        state = self.observe(commit=False)
        tool = self._find(state, tool_id)
        if slot_id != tool.home_holder:
            raise SkillError(f"{tool_id} belongs in {tool.home_holder}, not {slot_id}.")
        holder_arm = next((arm for arm, held in state.held.items() if held == tool_id), None)
        if holder_arm is None:
            raise SkillError(f"The gripper is not holding {tool_id}.")
        yield from self.adapter.place_task(tool_id, slot_id)
        if not self.adapter.verify_tool_location(tool_id):
            raise SkillError(f"Physical storage verification failed for {tool_id}.")
        result = self.observe(commit=holder_arm)
        self._emit(Receipt("place", tool_id, True, result.simulation_time, arm_id=holder_arm))

    def stage_task(self, tool_id: str, spot_id: str) -> Task:
        """Hand-off step: set a held tool on a free pad spot for the other arm to store."""
        state = self.observe(commit=False)
        self._find(state, tool_id)
        holder_arm = next((arm for arm, held in state.held.items() if held == tool_id), None)
        if holder_arm is None:
            raise SkillError(f"The gripper is not holding {tool_id}.")
        if spot_id not in state.pad:
            raise SkillError(f"Unknown staging spot: {spot_id}")
        if state.pad[spot_id] is not None:
            raise SkillError(f"{spot_id} is occupied by {state.pad[spot_id]}.")
        yield from self.adapter.stage_task(tool_id, spot_id)
        if not self.adapter.verify_staged(tool_id, spot_id):
            raise SkillError(f"Staging verification failed for {tool_id} on {spot_id}.")
        result = self.observe(commit=holder_arm)
        self._emit(Receipt("stage", tool_id, True, result.simulation_time, arm_id=holder_arm))

    def deploy_arm_task(self, arm_id: str) -> Task:
        self._check_deploy(self.observe(commit=arm_id), arm_id)
        yield from self.adapter.deploy_task(arm_id)
        result = self.observe(commit=arm_id)
        if result.arm_states.get(arm_id) != "working":
            raise SkillError(f"Physical deployment verification failed for {arm_id}.")
        self._emit(
            Receipt("deploy_arm", "", True, result.simulation_time, arm_id=arm_id, subject=arm_id)
        )

    def stow_arm_task(self, arm_id: str) -> Task:
        self._check_stow(self.observe(commit=arm_id), arm_id)
        yield from self.adapter.stow_task(arm_id)
        result = self.observe(commit=arm_id)
        if result.arm_states.get(arm_id) != "stowed":
            raise SkillError(f"Physical stow verification failed for {arm_id}.")
        self._emit(
            Receipt("stow_arm", "", True, result.simulation_time, arm_id=arm_id, subject=arm_id)
        )

    def is_blocker(self, error: BaseException) -> bool:
        """Whether a failed job may be retried instead of ending the run."""
        return self.adapter.is_blocker(error)

    def blocker_task(self, arm_id: str, error: BaseException, tools=()) -> Task:
        """Withdraw an arm after a blocker so its work can be retried; yields the incident."""
        return (yield from self.adapter.blocked_task(arm_id, str(error), tuple(tools)))

    def set_aside_task(self, tool_id: str) -> Task:
        """Put a held tool down on a clear bench spot; it is not stored and stays pickable."""
        return self.adapter.set_aside_task(tool_id)

    def can_reach(self, tool_id: str, arm_id: str) -> bool:
        """Whether an arm can physically reach a tool where it lies now."""
        return self.adapter.can_pick(tool_id, arm_id)

    def verify_tool_location(self, tool_id: str) -> bool:
        self._tool(tool_id)
        return self.adapter.verify_tool_location(tool_id)

    def verify_complete(self) -> bool:
        return self.adapter.verify_complete()
