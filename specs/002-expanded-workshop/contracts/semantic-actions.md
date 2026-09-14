# Contract: Semantic actions (external proposal boundary)

Phase 1 output. The strict JSON boundary that a future model provider must satisfy.
Extends the v0.1 contract; nothing existing is loosened.

## Principles

- Simulator-independent: no joint arrays, no raw MuJoCo types.
- Freshness: every motion proposal carries an observation timestamp; stale is rejected.
- Verification: receipts commit only after physical outcomes pass (constitution #3).

## Actions

| Action | Arguments | Preconditions (validated) | Receipt |
|--------|-----------|--------------------------|---------|
| `pick` | `tool_id` | Known id; not stored; not held by any arm; speed below threshold; inside the owning arm's workspace; accessibility corridor clear (else `blocked_by` returned) | pick + arm_id |
| `place` | `tool_id`, `holder_id` | `holder_id == home_holder`; held by the named arm; holder empty (verified live) | place + arm_id |
| `park` | `tool_id` | Held; target is the scene's parking strip (internal-only in v1: not exposed to external proposals) | park |
| `deploy_arm` | `arm_id` | Arm exists and is `stowed`; scene declares it deployable | deploy_arm |
| `stow_arm` | `arm_id` | Arm is `working`; gripper empty | stow_arm |
| `observe` | — | Always legal | — |

Rejections (examples, unchanged in spirit): unknown action, unknown ids, unexpected
fields, non-string ids, stale timestamp, wrong-holder placement, occupied gripper,
moving tool, out-of-workspace tool, deploy on an already-deployed arm.

## Schema sketch (JSON)

```json
{
  "proposal_id": "uuid4",
  "observation_time": 12.34,
  "action": "place",
  "arguments": {"tool_id": "socket_m13", "holder_id": "rail_m13"}
}
```

`deploy_arm`/`stow_arm` use `{"arm_id": "arm2"}`. Response receipts carry
`action`, `subject`, `arm_id`, `verified`, `simulation_time`.

## Compatibility

Scene 001 accepts exactly the v0.1 action set (no deploy/park) with v0.1 ids.
Scene 002 accepts the full set. The dispatcher is built from the scene manifest —
capability is declared per scene, not hardcoded.
