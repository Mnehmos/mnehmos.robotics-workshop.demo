"""Demonstrate the same narrow boundary a future LLM provider may invoke."""

from workshop.agent.proposals import execute_proposal
from workshop.robotics.adapter import MujocoAdapter
from workshop.skills import Workshop

workshop = Workshop(MujocoAdapter(seed=7))
while True:
    state = execute_proposal(workshop, {"action": "get_workspace_state"})
    misplaced = [tool for tool in state["tools"] if not tool["stored"]]
    if not misplaced:
        break
    tool = misplaced[0]
    execute_proposal(
        workshop,
        {
            "action": "pick",
            "arguments": {"tool_id": tool["id"]},
            "observed_at": state["simulation_time"],
        },
    )
    state = execute_proposal(workshop, {"action": "get_workspace_state"})
    execute_proposal(
        workshop,
        {
            "action": "place",
            "arguments": {"tool_id": tool["id"], "slot_id": tool["home_slot"]},
            "observed_at": state["simulation_time"],
        },
    )
assert workshop.verify_complete()
print("Six wrenches physically verified through the proposal boundary.")
