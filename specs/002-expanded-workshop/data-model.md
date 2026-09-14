# Data Model: Expanded multi-scene workshop

Phase 1 output. Simulator-independent data shapes; physics lives only in `robotics/`.
All positions are metres in world coordinates; angles radians; ids stable strings.

## Entities

### StorageKind (enum)

`bench_slot` | `wall_peg` | `rail_post`

### ToolSpec *(immutable, scene-declared)*

| Field | Type | Notes |
|-------|------|-------|
| `id` | str | Unique within the scene (`wrench_8`, `wrench_m10`, `wrench_sae_half`, `socket_m13`, `socket_sae_three_eighths`) |
| `kind` | str | `wrench_metric` \| `wrench_sae` \| `socket_metric` \| `socket_sae` |
| `size_label` | str | Display: `"10"`, `"1/2"` |
| `size_mm` | float | Numeric size for geometry ordering (SAE converted) |
| `length` | float | Body length used by geometry and spawn footprints |
| `home_holder` | str | Holder id |

### HolderSpec *(immutable, scene-declared)*

| Field | Type | Notes |
|-------|------|-------|
| `id` | str | `slot_8` (scene 001, unchanged), `wall_m10`, `bench_sae_half`, `rail_m13` |
| `kind` | StorageKind | Drives verification predicate + approach frame |
| `position` | (x, y, z) | Reference point (slot centre, peg point, post top) |
| `yaw` | float | Expected tool heading about the approach axis |
| `accepts` | str | Tool id assigned at declaration (1:1) |

### ArmSpec *(immutable, scene-declared)*

| Field | Type | Notes |
|-------|------|-------|
| `id` | str | `arm1` (fixed), `arm2` (deployable) |
| `mount` | str | `fixed` \| `pedestal_hinge` |
| `prefix` | str | MJCF name prefix; arm1 keeps the unprefixed vendor names |
| `workspace` | box | Conservative xyz bounds validated by IK |
| `deployable` | bool | True ⇒ exposes deploy/stow |

### ScatterProfile *(immutable, scene-level)*

| Field | Type | Notes |
|-------|------|-------|
| `name` | str | `clear` \| `clutter` |
| `region` | box(es) | Legal spawn volume(s) per zone |
| `piles` | int | 0 for clear; declared pile count for clutter |
| `depth` | int | Max tools per pile (≤ 2 in v1) |

### SceneManifest *(immutable, registered)*

| Field | Type | Notes |
|-------|------|-------|
| `id` | str | `"001"`, `"002"` — CLI/report key |
| `title`, `blurb`, `capability` | str | Menu text; capability = the observable claim |
| `tools` | tuple[ToolSpec, …] | The declared catalog |
| `holders` | tuple[HolderSpec, …] | Homes, one per tool |
| `arms` | tuple[ArmSpec, …] | ≥ 1 |
| `scatter` | ScatterProfile | Default profile; `clutter` variant selectable |
| `action_bound` | int | Planner safety bound (scaled to catalog) |

### ToolState *(observed, frozen dataclass — extends v0.1)*

| Field | Type | Notes |
|-------|------|-------|
| `id`, `kind`, `size_label`, `home_holder` | — | Mirrors ToolSpec |
| `position` | (x, y, z) | Body pose |
| `yaw` | float | World heading |
| `speed` | float | Linear speed |
| `stored` | bool | Holder-kind verification passed |
| `held` | bool | In *some* gripper |
| `blocked_by` | tuple[str, …] | Observed corridor blockers (clutter mode; empty otherwise) |
| `parked` | bool | Placed on a parking strip awaiting normal pickup |

### WorkspaceState *(observed, frozen)*

`seed`, `simulation_time`, `tools: tuple[ToolState, …]`,
`held: dict[arm_id, tool_id | None]`, `arm_states: dict[arm_id, ArmState]`
(`stowed` | `deploying` | `working` | `stowing`). Back-compat property `held_tool`
returns the single held tool when exactly one gripper is loaded.

### Receipt *(extends v0.1)*

`action` (`pick` | `place` | `park` | `deploy_arm` | `stow_arm`),
`subject` (tool id or arm id; v0.1 `tool_id` field kept as alias),
`arm_id`, `verified: bool`, `simulation_time`.

### RunReport *(schema v2 — superset of v0.1)*

Adds `scene`, `scatter_profile`, `arm_states_final`, deploy/stow receipts inside
`actions`. Every v0.1 key remains with the same meaning; `replay` command includes
`--scene`.

## Validation rules (from the spec)

- Tool ids unique per scene; every tool's `home_holder` exists, is 1:1, and its `kind`
  matches the tool kind (`wrench_*` → `bench_slot`/`wall_peg`, `socket_*` → `rail_post`).
- Catalog and holders are frozen per scene id; changing them is a scene revision, not a
  runtime mutation.
- Seeds: 32-bit unsigned, validated as today; same seed + profile ⇒ identical layout.
- `arm2` tasks are rejected unless `ArmState == working`; deploy/stow receipts require
  physical verification (angle, speed, contacts).
- `park` only targets the reserved parking strip; parking a tool never marks it stored.

## State transitions

Arm: `stowed → deploying → working → stowing → stowed` (deploy/stow verify each hop;
failure halts and records honestly). Tool: `bench/pile → held → parked|stored`;
`stored → misplaced` only via re-observation after physical disturbance (final verifier
requires all stored simultaneously).
