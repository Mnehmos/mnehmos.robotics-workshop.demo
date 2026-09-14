# Data Model: Simultaneous dual-arm cleanup with handoffs

Phase 1 output. Extends `specs/002-expanded-workshop/data-model.md`; unchanged entities are
not repeated. World coordinates in metres, angles in radians, ids are stable strings.

## New and changed entities

### StagingSpot *(immutable, scene-declared)*

| Field | Type | Notes |
|-------|------|-------|
| `id` | str | `pad_left` (y = −0.17), `pad_right` (y = +0.17) |
| `position` | (x, y, z) | Spot centre on the pad top (x = 0.72, z = pad top 0.012) |
| `yaw` | float | Long-tool heading on the pad (±π/2: length along y) |

### HandoffPad *(immutable, scene-declared; `SceneManifest.pad`)*

| Field | Type | Notes |
|-------|------|-------|
| `body` | str | Support body name used for verification (`handoff_pad`) |
| `spots` | tuple[StagingSpot, …] | 2 in scene 002 |
| `zone_x` | (float, float) | Shared lease band `(0.60, 0.84)` |

Scene 001 declares no pad (`None`).

### ScatterProfile *(changed)*

| Field | Type | Notes |
|-------|------|-------|
| `handoff_count` | int | Tools per seed spawned in the non-storing arm's region; 0 for scene 001; 12 for scene 002 clear |

Spawn zones keep `arm_id`, `kinds`, `x`, `y`, `inner`, `outer`, `forbidden`; scene 002 zones
exclude the lease band, wall standoff, storage, and pad.

### ToolState *(observed, changed)*

| Field | Type | Notes |
|-------|------|-------|
| `staged` | str \| None | Staging spot id when the tool rests verified on the pad; never implies `stored` |
| `claimed_by` | str \| None | Arm id holding a job on this tool (planner-side bookkeeping echoed for display) |

### WorkspaceState *(observed, changed)*

| Field | Type | Notes |
|-------|------|-------|
| `pad` | dict[spot_id, tool_id \| None] | Occupancy from physical observation |
| `arm_phases` | dict[arm_id, str] | Current action text per arm (display) |

### MotionSegment *(runtime, robotics layer)*

| Field | Type | Notes |
|-------|------|-------|
| `arm_id` | str | Owner |
| `t_start`, `t_end` | float | Simulated seconds |
| `q_start`, `q_end` | joint vectors | Internal only — never crosses the skills boundary |
| `profile` | str | `minimum_jerk` |

### ZoneLease *(runtime, robotics layer)*

`holder: arm_id | None`, `acquired_at: float`. Exactly one holder at a time.

### ArmJob *(runtime, planning layer)*

| Field | Type | Notes |
|-------|------|-------|
| `arm_id` | str | Executing arm |
| `kind` | enum | `DIRECT` \| `STAGE` \| `COLLECT` |
| `tool_id` | str | Claimed tool |
| `spot_id` | str \| None | Reserved staging spot (`STAGE`) or source spot (`COLLECT`) |

### HandoffEvent *(report)*

`tool_id`, `staged_by`, `spot_id`, `staged_at`, `collected_by`, `stored_at`.

### Receipt *(changed)*

`action` adds `stage`. `pick` receipts carry the executing `arm_id`, which may differ from
the tool's storing arm.

## Validation rules

- Every legal spawn pose is inside at least one arm's pick reach and outside the lease band,
  wall standoff, storage units, and pad.
- Exactly `handoff_count` tools per seed spawn in the non-storing arm's region; same seed ⇒
  same selection and poses.
- A tool may be claimed by at most one arm; a spot may be reserved or occupied by at most one tool.
- `stage` requires: tool held by the acting arm; spot free and reserved by that arm; acting arm
  holds the zone lease. Success requires pad support contact, spot distance ≤ 0.020 m,
  orientation (flat or upright), and rest.
- A staged tool is never `stored`; storage verification is unchanged per holder kind.
- An arm's grasp bookkeeping changes only at its own action boundaries.

## State transitions

Tool: `scattered → held(arm A) → staged(spot) → held(arm B) → stored`, or
`scattered → held(storing arm) → stored`. Any verification failure halts the run.

Spot: `free → reserved(arm A) → occupied(tool) → free` (after collection lift).

Arm: `stowed → deploying → working ⇄ waiting → stowing → stowed`; `waiting` holds position
while the lease is held by the other arm or no job is available yet.
