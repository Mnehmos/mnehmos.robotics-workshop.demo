# Contract: Semantic actions for cooperative execution

Phase 1 output. Extends `specs/002-expanded-workshop/contracts/semantic-actions.md`.
Nothing existing is loosened; the external JSON proposal boundary is unchanged.

## Principles

- Simulator-independent: no joint arrays or raw simulator types cross this boundary.
- Each action validates against a fresh observation that commits only the acting arm.
- A receipt is issued only after the physical outcome verifies (constitution #3).

## Actions

| Action | Arguments | Preconditions (validated) | Physical verification | Receipt |
|--------|-----------|---------------------------|-----------------------|---------|
| `pick` | `tool_id`, `arm_id` (optional; defaults to the storing arm) | Known tool; not stored; not held; not claimed by the other arm; at rest; inside `arm_id`'s pick reach; arm working and empty | Two finger contacts; lifted ≥ 0.17 m | `pick`, `arm_id` |
| `place` | `tool_id`, `holder_id` | `holder_id == home_holder`; held by the storing arm | Holder-kind predicate after bounded settle (≤ 1.5 s) | `place`, `arm_id` |
| `stage` *(internal)* | `tool_id`, `spot_id` | Held by `arm_id`; spot free and reserved by `arm_id`; `arm_id` holds the zone lease | Pad support, ≤ 20 mm from spot, flat/upright, at rest | `stage`, `arm_id`, `spot_id` |
| `deploy_arm`, `stow_arm` | `arm_id` | As in feature 002 | As in feature 002 | unchanged |
| `observe` | — | Always legal | — | — |

`stage` is internal to the cooperative planner (like `park`); external proposals keep the
feature-002 action set.

## Cooperative execution semantics

- Actions run as **tasks**: starting an action returns immediately with a running task for
  that arm; both arms' tasks advance in the same physics steps; receipts arrive in
  completion order.
- A task entering the shared band first acquires the zone lease; if it is held, the task
  waits holding position. The lease is released after the arm retreats out of the band.
- Before each motion segment, the swept path is checked against the other arm's in-flight
  segment on a shared timeline; a conflict makes the task wait and re-plan the segment
  (bounded), never move into contact.
- Any rejected contact, failed verification, or exceeded wait bound stops **all** tasks;
  both arms hold position; the run fails honestly with the seed preserved.
- Pause, cancel, reset, speed, and recording act on the shared stepping loop, therefore on
  both arms together.

## Rejections (examples)

Unknown tool/spot; tool claimed by the other arm; spot reserved by the other arm; staging
without the lease; staging a tool the acting arm does not hold; picking outside the acting
arm's reach; placing into a holder the acting arm does not own.

## Compatibility

Scene 001: exactly the feature-002 behaviour for its single arm (`pick(tool_id)` without
`arm_id`, no `stage`, no lease, blocking execution).
