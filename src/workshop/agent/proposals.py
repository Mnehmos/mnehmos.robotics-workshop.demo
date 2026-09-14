"""Validate external semantic proposals without exposing joints or simulator state writes."""

import json
import math
from dataclasses import asdict, dataclass

from workshop.skills.api import SkillError, Workshop

FIELDS = {
    "get_workspace_state": set(),
    "get_misplaced_tools": set(),
    "pick": {"tool_id"},
    "place": {"tool_id", "slot_id"},
    "verify_tool_location": {"tool_id"},
}


@dataclass(frozen=True)
class Proposal:
    action: str
    arguments: dict[str, str]
    observed_at: float | None = None

    @classmethod
    def parse(cls, payload: str | dict) -> "Proposal":
        try:
            data = json.loads(payload) if isinstance(payload, str) else payload
        except (json.JSONDecodeError, TypeError) as exc:
            raise SkillError("Proposal must be valid JSON.") from exc
        if not isinstance(data, dict) or set(data) - {"action", "arguments", "observed_at"}:
            raise SkillError("Proposal must contain only action, arguments, and observed_at.")
        action, arguments = data.get("action"), data.get("arguments", {})
        if not isinstance(action, str) or action not in FIELDS:
            raise SkillError("Unknown semantic capability.")
        if (
            not isinstance(arguments, dict)
            or set(arguments) != FIELDS[action]
            or any(not isinstance(value, str) for value in arguments.values())
        ):
            raise SkillError(f"Invalid arguments for {action}.")
        observed = data.get("observed_at")
        if observed is not None and (
            isinstance(observed, bool)
            or not isinstance(observed, (int, float))
            or not math.isfinite(observed)
        ):
            raise SkillError("observed_at must be a finite simulation timestamp.")
        if action in {"pick", "place"} and observed is None:
            raise SkillError("Motion proposals require the observation's simulation timestamp.")
        return cls(action, arguments.copy(), observed)


def execute_proposal(workshop: Workshop, payload: str | dict):
    proposal = Proposal.parse(payload)
    state = workshop.observe()
    if (
        proposal.observed_at is not None
        and abs(proposal.observed_at - state.simulation_time) > 0.001
    ):
        raise SkillError("Stale world observation; observe again before proposing motion.")
    result = getattr(workshop, proposal.action)(**proposal.arguments)
    if isinstance(result, tuple):
        return [asdict(item) for item in result]
    if hasattr(result, "__dataclass_fields__"):
        return asdict(result)
    return result
