import pytest

from workshop.agent.proposals import Proposal
from workshop.skills.api import SkillError


@pytest.mark.parametrize(
    "payload",
    [
        "not JSON",
        [],
        {"action": "set_joints", "arguments": {"joints": []}},
        {"action": "pick", "arguments": {"tool_id": "wrench_8"}},
        {"action": "pick", "arguments": {"tool_id": 8}, "observed_at": 0},
        {"action": "pick", "arguments": {"tool_id": "wrench_8", "force": "100"}, "observed_at": 0},
        {"action": "pick", "arguments": {"tool_id": "wrench_8"}, "observed_at": float("nan")},
        {"action": "pick", "arguments": {"tool_id": "wrench_8"}, "observed_at": True},
        {"action": "get_workspace_state", "joints": []},
        {"action": ["pick"]},
    ],
)
def test_untrusted_proposals_fail_closed(payload):
    with pytest.raises(SkillError):
        Proposal.parse(payload)


def test_read_only_observation_needs_no_timestamp():
    assert Proposal.parse('{"action":"get_workspace_state"}').arguments == {}
