---
description: "Task list for feature 002 implementation"
---

# Tasks: Expanded multi-scene workshop

**Input**: Design documents from `/specs/002-expanded-workshop/`

**Prerequisites**: plan.md, spec.md, research.md, data-model.md, contracts/

**Tests**: Required — the engineering contract mandates physical outcome tests for
physics changes ("Physics changes need physical outcome tests. Preserve failed seeds
as regression cases."), so each story includes test tasks.

**Organization**: Grouped by user story (P1 menu → P2 catalog/storage → P3 second arm
→ P4 clutter), each independently testable.

## Format: `[ID] [P?] [Story] Description`

- **[P]**: Parallelizable (different files, no unfinished dependencies)
- **[Story]**: US1–US4 mapping to spec.md priorities

## Path Conventions

Single project: `src/`, `tests/`, `scripts/`, `sim/`, `docs/` at repository root.

## Live reconciliation · 2026-09-13

This audit supersedes stale progress assumptions in the original plan. Checked tasks
have their listed implementation in the live tree; separate physical acceptance tasks
remain open. Current catalog: **37 tools**, after feature 003 added two levels and two
pry bars to the original 33. The original T001 amendment below records its historical
33-tool scope; the constitution and feature documents still need the follow-up update.

Local gates after the layout repair: **52 tests passed in 139.17 s**; Ruff lint and
format checks passed (41 files). These tests do not include full scene-002 acceptance.
See the single [current handoff](../../docs/handoffs/2026-09-13-expanded-workshop-wip.md)
for evidence and the ordered recovery path.

| Tasks | Built evidence and remaining work |
|---|---|
| T002, T006, T008 | Immutable declarations, per-arm adapter registry, holder dispatch, and catalog-driven planner exist. Scene-001 scenarios pass; expanded physical acceptance is tracked separately. |
| T003 | Catalog and validation exist, but nine SAE holders share only two positions. Repair physical assignments and validate spacing before marking complete. |
| T004, T005 | Panda prefixing and scene registry are implemented. Their specified dedicated test files are missing. |
| T007 | Per-arm and wrong-holder checks exist. Occupied-holder rejection is missing. |
| T009–T012 | Menu, navigation, scene switching, plain-launch menu, and CLI selection are implemented. Dedicated CLI scenarios remain T014. |
| T013 | Schema-v2 reports are implemented. `test_reports.py` still needs scene, profile, and arm-receipt assertions. |
| T015, T016 | Catalog labels exist. Clear scatter now packs largest footprints first; seven expanded-layout regression seeds pass. Actual arm reachability is a separate outstanding motion issue. |
| T017–T019 | Scene geometry and placement paths exist. Duplicate SAE holders, arm-2 IK, wall placement, and long-tool holes prevent acceptance. |
| T020, T028 | Grouped progress, current action, arm states, and action receipts are displayed. |
| T021 | Exporter supports both scenes; current geometry exports still need regeneration and comparison. |
| T022, T023 | Dedicated catalog/holder tests and a complete expanded-cleanup scenario are missing. |
| T024–T027 | Deploy/stow, per-arm motion, allocation and skill/planner wiring exist. Isolated earlier successes and one current deploy do not satisfy the full listed physical requirements. |
| T029, T030 | Dedicated dual-arm guards and full deploy/far-zone/stow scenarios are missing. |
| T031 | Clutter profile exists; the sampler still ignores piles/depth and produces clear scatter. |
| T032, T033 | Blocker observation, park and planner branches exist in `adapter.py`/`cleanup.py`. Accessibility, unsupported-pile guards and physical parking remain unverified. |
| T034, T035 | Verify CLI still handles only scene 001; clutter scenarios are missing. |
| T036–T040 | Current-scope documentation, full scene-002 gates, quickstart and physical acceptance remain open. |
| T041, T042 | Record toggle and finalization are built. Remaining visible-error behavior and recording/outcome equality are split into T042 below. |

---

## Phase 1: Setup (Governance)

**Purpose**: The constitution must permit the expanded scope before implementation.

- [x] T001 Amend `.specify/memory/constitution.md`: principle 6 "six released, stable
  wrenches" → "every tool of the scene's declared catalog physically stored per its
  holder kind"; principle 7 bounded scope → per-scene manifest bounds (scene 001 keeps
  v0.1 bounds; scene 002 declares two arms incl. one deployable, 33 tools, three
  storage types, expanded bench + wall). Keep exclusions: no sensing, ROS, hardware,
  mobile robots, model providers. Append amendment note per the file's amendment clause
  (concrete behavior change, affected verification, compatibility consequences) and
  reference `specs/002-expanded-workshop/`.

---

## Phase 2: Foundational (Blocking Prerequisites)

**Purpose**: Types, catalogs, and the dual-Panda loader all stories depend on.
Scene 001 behavior must remain identical throughout.

- [x] T002 [P] Generalize `src/workshop/world/models.py`: add frozen dataclasses
  `StorageKind` (bench_slot|wall_peg|rail_post), `ToolSpec` (id, kind
  wrench_metric|wrench_sae|socket_metric|socket_sae, size_label, size_mm, length,
  home_holder), `HolderSpec` (id, kind, position, yaw, accepts), `ArmSpec` (id, mount
  fixed|pedestal_hinge, prefix, workspace box, deployable), `ScatterProfile` (name,
  regions, piles, depth), `SceneManifest` (id, title, blurb, capability, tools,
  holders, arms, scatter, action_bound). Extend `ToolState` (kind, size_label,
  home_holder, blocked_by, parked) and `WorkspaceState` (held per arm dict, arm_states)
  keeping `held_tool` as a back-compat property. Keep v0.1 `SIZES`/`Slot` shims so
  `layout.py` and tests keep importing until T005/T006 migrate them.
- [ ] T003 [P] Create `src/workshop/world/catalog.py`: scene 001 catalog reproducing
  today's exact ids/geometry (`wrench_8`…`wrench_17`, `slot_8`… bench slots at
  x=0.65, spacing 0.095) and scene 002 catalog per data-model.md: metric wrenches
  8–19 mm (12, wall_peg `wall_m*`), SAE wrenches 1/4–3/4 in (9, bench_slot
  `bench_sae_*`), metric sockets {8,10,11,13,14,17} and SAE sockets
  {1/4,5/16,3/8,7/16,1/2,9/16} (rail_post `rail_*`); ids per data-model.md
  (`wrench_m10`, `wrench_sae_half`, `socket_m13`). Validate: unique tool ids, 1:1
  holder assignment, kind↔holder-kind match (wrench→bench_slot|wall_peg,
  socket→rail_post), SAE size_mm = inches×25.4.
- [ ] T004 [P] Create `src/workshop/robotics/panda.py`: `load_panda(prefix)` parses the
  vendored `sim/robots/panda/panda.xml`, prefixes every named element (bodies, joints,
  actuators, geoms, sites, materials, textures, meshes) and rewrites internal
  references (material=, mesh=, actuator joint=, exclude body1/body2); returns the
  subtree for insertion under a parent body. Vendor files stay byte-immutable. Add
  `tests/unit/test_panda_prefix.py`: compile a scene containing two prefixed Pandas via
  `MjModel.from_xml_string` (unique names, no dangling references; arm1 keeps
  unprefixed names).
- [ ] T005 Create `src/workshop/scenes.py`: ordered `SCENES` registry of
  `SceneManifest` (001 fully populated from T003; 002 registered with its catalog,
  arms, scatter `clear`, capability text) + `get_scene(id)` raising a typed error for
  unknown ids; single source for menu, CLI defaults, planner bounds. Add
  `tests/unit/test_scenes.py` (registry integrity: ordered, unique ids, catalog valid).
- [x] T006 Refactor `src/workshop/robotics/adapter.py` to be manifest-driven while
  scene 001 stays behaviorally identical: adapter takes a `SceneManifest`; build an
  internal arm registry (per arm: qpos indices, dof indices, joint limits, grasp site,
  gripper ctrl index, body masks) resolving names by `ArmSpec.prefix`; `observe()`
  iterates the manifest catalog; verification dispatches by holder kind (bench_slot
  predicate = today's: xy<13 mm, z<4 mm, yaw<0.12 rad, Rzz>0.98, speed<0.015 m/s and
  <0.1 rad/s, rack support contact). Runtime stays single-arm here.
- [ ] T007 Refactor `src/workshop/skills/api.py` to manifest-driven preconditions:
  workspace check against the tool's owning arm box (replacing the hardcoded
  0.12<x<0.77 literals), per-arm occupancy in observe, holder-kind-aware place
  precondition (wrong holder/occupied holder rejected). Public signatures pick/place/
  verify unchanged; `Workshop(MujocoAdapter(seed, scene=...))` selects the scene.
- [x] T008 Generalize `src/workshop/planning/cleanup.py`: iterate the scene catalog
  (deterministic order by size_mm then id), action bound from `SceneManifest.
  action_bound`, re-observe after every action (unchanged), final `verify_complete()`
  over the whole catalog. Scene 001 bound stays 18.

**Checkpoint**: All gates pass with scene 001 behavior identical:
`uv run --extra dev ruff check src tests scripts`, `ruff format --check`,
`pytest -q`, `uv run python scripts/verify.py` (10 seeds, unchanged timings within
noise).

---

## Phase 3: User Story 1 — Pick any demo from a launch menu (P1) — MVP

**Goal**: A navigable launch menu (viewer overlay) + CLI scene selection; scene 001
remains selectable and unchanged; reports record scene identity.

**Independent Test**: `uv run python scripts/run_demo.py --list-scenes` prints the
registry; `--scene 001 --headless --seed 42` exits 0 with 6/6 stored (v0.1 acceptance);
interactively, Up/Down/Enter selects a scene and `M` returns to the menu after a run.

- [x] T009 [P] [US1] Create `src/workshop/menu.py`: menu model (ordered scenes from
  `scenes.SCENES`, cursor, select/quit) — pure state, no rendering. Unit tests in
  `tests/unit/test_menu.py` (navigation wrap-around, selection, invalid input safety).
- [x] T010 [P] [US1] Add `menu_screen(...)` to `src/workshop/display.py` rendering the
  scene list (title, blurb, capability line, key hints) in the existing PIL-overlay
  style; render loop stays physics-free.
- [x] T011 [US1] Wire the menu into `src/workshop/viewer.py`: boot into menu state
  (Up/Down/Enter, click, Esc quits); on selection rebuild adapter+Run for that scene;
  new key `M` exits a scene to the menu (cancel active run via existing
  `cancel_requested`, save report, rebuild). In-scene keys (Space/N/R/X/C/±/S/Esc)
  unchanged.
- [x] T012 [P] [US1] Extend `src/workshop/cli.py` per contracts/cli-and-reports.md:
  `--scene ID` (default `001`), `--list-scenes`, `--clutter` (rejects scenes without a
  clutter profile with exit 2); `--replay` reads `scene` (default `001`) + seed.
- [ ] T013 [US1] Extend `src/workshop/runner.py` to report schema v2 per
  contracts/cli-and-reports.md: `scene`, `scatter_profile`, arm receipts in `actions`
  (v0.1 keys and semantics unchanged), `arm_states_final`, replay command includes
  `--scene`; scene-001 report path stays `run-SEED.json`, scene 002 uses
  `run-002-SEED.json`. Update `tests/integration/test_reports.py` accordingly.
- [ ] T014 [US1] Scenario test `tests/scenarios/test_scene_selection.py`: headless
  `--scene 001 --seed 42` run passes with report `scene == "001"` and 6/6 stored;
  `--scene 999` exits 2 with a typed error; `--list-scenes` lists every registered id.
- [x] T041 [US1] Record toggle in `src/workshop/viewer.py` (FR-020): key `V` and window-title
  indicator arm recording; on run start with recording armed, a `Recorder`
  (`src/workshop/recording.py`) captures frames via the run's step hook from run start;
  on run end (complete/failed/cancelled) the MP4 finalizes to the report directory
  (`record-SEED.mp4`; scene 002 `record-002-SEED.mp4`). Remaining failure presentation
  and physical equivalence validation are tracked in T042.
- [ ] T042 [US1] Finish the remaining FR-020 acceptance from T041: missing video extras
  must disarm recording with a message visible inside the viewer (currently console
  output). Add a real recording-on/off same-seed scenario asserting identical physical
  outcomes and a playable finalized video. Preserve the seed-8 display-polling regression.

**Checkpoint**: Menu MVP shippable — old demo preserved and selectable.

---

## Phase 4: User Story 2 — Full tool catalog in varied storage (P2)

**Goal**: Scene 002 (single-arm configuration first): expanded bench, wall pegs,
slotted SAE rack, socket rails, 37 tools including feature 003, seeded scatter, full verified cleanup.

**Independent Test**: `uv run python scripts/run_demo.py --scene 002 --headless
--seed 7` verifies all 37 tools stored (16 wall_peg, 9 bench_slot, 12 rail_post) and
exits 0.

### Implementation

- [x] T015 [P] [US2] Extend `scripts/generate_labels.py` to emit label PNGs for every
  catalog size label (SAE as fractions "1/2", metric plain "10"; sockets suffixed)
  into `sim/assets/`; deterministic output committed. Regenerate assets.
- [x] T016 [P] [US2] Extend `src/workshop/world/layout.py`: manifest-driven clear
  sampler — spawn footprints per tool kind (wrench: existing rectangle/SAT math
  parameterized by length; socket: disc), per-zone region boxes + per-arm annulus
  bounds from the manifest, gripper-clearance reservation, seeded reproducibility
  (32-bit seed validation unchanged), and a reserved parking strip region declaration.
  Keep the scene-001 sampler behavior byte-identical for its region.
- [ ] T017 [US2] Extend `src/workshop/robotics/scene.py` with the full scene-002
  composition driven by the manifest (both stories share this geometry): wider bench
  with far zone + pedestal bay, hinged pedestal at the far end with arm 2 mounted
  (`load_panda("a2_")` from T004; hinge held at 0° = working position in this story),
  back-wall panel + pegboard (12 pegs, 2 rows), slotted SAE rack in the far zone,
  two socket rails (one per zone), metric/SAE wrench bodies (v0.1 primitive style;
  SAE length from size_mm), socket bodies (cylinder + label band, single declared
  drive size), per-scene cameras + statistic. Scene 001 builder output unchanged.
- [ ] T018 [US2] Add holder-kind verification predicates to
  `src/workshop/robotics/adapter.py` per research.md R3: `wall_peg` (horizontal
  approach; wrench plane parallel to wall — thickness axis ≈ wall normal; handle down;
  peg/panel support contact; xy<13 mm of peg point) and `rail_post` (socket axis
  vertical Rzz>0.98; seated xy<10 mm, z<4 mm; rail/post support contact); generalize
  `down_rotation(yaw)` to an approach frame per holder kind (IK workspace guard
  unchanged in meaning).
- [ ] T019 [US2] Teach pick/place in `src/workshop/robotics/adapter.py` the socket
  grasp (side grasp on cylinder, yaw aligned to approach) and the wall-peg place
  (horizontal transfer using the measured grasp offset, as v0.1 does for slots).
- [x] T020 [P] [US2] Make `src/workshop/display.py` sidebar manifest-driven: grouped
  progress per tool set (Metric wrenches / SAE wrenches / Metric sockets / SAE
  sockets) with stored counts + bars, list of non-stored tools, current action;
  scene 001 keeps today's six-row layout from the same data.
- [ ] T021 [US2] Extend `scripts/export_scene.py` to write every registered scene
  (`sim/scenes/wrench_bench.xml` regenerated — diff must be semantically null for
  001 — and `sim/scenes/expanded_workshop.xml`).
- [ ] T022 [P] [US2] Unit tests `tests/unit/test_catalog.py` (T003 constraints) and
  `tests/integration/test_holder_predicates.py` (synthetic poses: flat slot pass/reject,
  hanging-peg orientation pass/reject, seated-socket pass/reject with the exact
  tolerances from T018).
- [ ] T023 [US2] Scenario test `tests/scenarios/test_expanded_cleanup.py`: scene 002
  declared seed full cleanup (37/37 stored, exit 0; each tool placed by its
  zone-owning arm); wrong-holder placement attempt rejected (skill precondition).
  Mark long-running physics with the repo's slow convention if needed; runtime budget
  per plan.md (< 15 min target — measure and record in the task notes).

**Checkpoint**: Expanded scene demoable on one arm; menu now offers a real 002.

---

## Phase 5: User Story 3 — Expanded work area with deployable second arm (P3)

**Goal**: Far-zone coverage by a second Panda on a hinged pedestal; stowed→deployed
swivel at run start; stow at end; serialized shared zone; zero unintended contacts.

**Independent Test**: Seeded scene-002 run containing far-zone tools completes them
via arm2; deploy receipt verified (hinge angle, ~zero speed, no unintended contact);
stowed arm records zero contacts before deployment.

- [ ] T024 [US3] Stowed start + choreography on the existing scene-002 composition
  (geometry from T017 is shared): in `src/workshop/robotics/adapter.py` + `src/
  workshop/scenes.py`, reset() initializes the hinge at the stowed angle (~+90°:
  arm horizontal below/beyond the bench edge, clear of all work) for scenes whose
  profile requests it, and the deploy/stow actuator path is exercised end to end;
  manifest gains the stow/deploy profile flag.
- [ ] T025 [US3] Implement `deploy_arm`/`stow_arm` in `src/workshop/robotics/
  adapter.py`: joint-space servo of the hinge with swept preflight on scratch data
  (existing sampler), settle, then physical verification — hinge within tolerance of
  target, joint speed ≈ 0, zero unintended contacts; `arm_states` transitions
  stowed→deploying→working→stowing→stowed; failure halts honestly (MotionError path).
- [ ] T026 [US3] Multi-arm runtime in `src/workshop/robotics/adapter.py`: IK per arm
  against its own grasp site/limits (T006 registry), per-arm gripper ctrl, robot
  contact mask = union of both arms (excludes only modeled mounts), deterministic
  allocation (tool's home holder picks its arm; pick pose must be inside that arm's
  workspace or the action is rejected), shared-zone mutex serializing concurrent
  motion claims (planner is sequential; the mutex is the guard that fails loudly if
  that is ever violated).
- [ ] T027 [US3] Skills + planner: `deploy_arm`/`stow_arm` receipts in
  `src/workshop/skills/api.py` (preconditions: deployable arm, correct state, empty
  gripper for stow); `CleanupPlanner` deploys at run start, stows after final
  verification, routes pick/place to the allocated arm (`Receipt.arm_id`).
- [x] T028 [P] [US3] Viewer/sidebar: arm state line ("ARM 2 · stowed/deploying/
  working") in `src/workshop/display.py`; deploy/stow receipts printed by the
  viewer/CLI action printers (`src/workshop/viewer.py`, `src/workshop/cli.py`).
- [ ] T029 [P] [US3] Integration tests `tests/integration/test_dual_arm.py`: dual
  scene compiles; deploy preflight rejects an obstructed swing (blocking geom fixture)
  before any live motion; stowed-arm zero-contact guard during an arm-1 motion;
  allocation determinism (same state ⇒ same arm) and rejection when the pick pose is
  outside the owner's workspace.
- [ ] T030 [US3] Scenario test `tests/scenarios/test_deploy_and_far_zone.py`:
  declared seed where far-zone tools exist — deploy receipt verified, far-zone tools
  completed by arm2 (report arm_id), zero unintended-contact failures, final all-37
  verification, arm2 stow receipt at completion.

**Checkpoint**: Two-arm expanded demo with the swivel-up flourish, fully verified.

---

## Phase 6: User Story 4 — Sift through overlapping clutter (P4)

**Goal**: Bounded overlapping piles; accessibility-aware sifting with parking;
honest failures preserved as regression seeds.

**Independent Test**: `--scene 002 --clutter --headless --seed 11` either verifies
full storage or exits 1 with an honest report whose seed replays identically; receipts
show park-before-pick for blocked targets.

- [ ] T031 [P] [US4] Clutter sampler in `src/workshop/world/layout.py`: profile
  `clutter` (declared 6–8 piles, depth ≤ 2) — sample clear layout, then stack a second
  tool on a placed one (small xy offset, z = one thickness, small random yaw) and let
  physics settle into real contact; same seed ⇒ identical layout. Unit tests in
  `tests/unit/test_layout.py`: reproducibility, pile count/depth bounds, spawn
  footprint legality for every catalog kind.
- [ ] T032 [US4] Create `src/workshop/planning/clutter.py`: accessibility check — the
  grasp-corridor rectangle (existing SAT math around the pick pose, per-kind
  footprint) must be clear of other tools' footprints; returns `blocked_by` ids;
  blocker policy = relocate the corridor-overlapping tool to the reserved parking
  strip via normal pick + park (parked tools are misplaced, never stored).
- [ ] T033 [US4] Wire sifting into `CleanupPlanner` + `Workshop.park` in
  `src/workshop/skills/api.py` (internal capability, not exposed to external
  proposals per contracts/semantic-actions.md): prefer accessible tools; park blockers
  before a blocked pick; re-observe after every action; unsupported configurations
  (deeper-than-declared piles, wedged tools) stop honestly via the existing failure
  path, and the failing seed+profile is recorded in the report for replay.
- [ ] T034 [P] [US4] Extend `scripts/verify.py`: `--scene`, `--clutter`; scene 001
  default seed set unchanged; scene 002 declared 3-seed sweeps for clear and clutter
  (honest outcomes: a failing clutter seed must not fail the sweep unless its replay
  differs from its first outcome — regressions are outcome changes, not failures).
- [ ] T035 [US4] Scenario tests `tests/scenarios/test_clutter_baseline.py`: one
  declared clutter seed completes with park receipts before blocked picks and full
  final verification; a crafted unresolvable configuration (fixture) fails honestly,
  report preserves seed+profile, and replaying that seed reproduces the failure
  deterministically.

**Checkpoint**: Clutter baseline demoable; general clutter planner remains future work.

---

## Phase 7: Polish & Cross-Cutting Concerns

- [ ] T036 [P] Update `README.md`: two scenes, menu + `M`/arrow controls, new CLI
  flags, scene-002 description, updated verification section; `Start Demo.cmd`
  unchanged behavior (menu boots).
- [ ] T037 [P] Update `docs/architecture/ARCHITECTURE_CARD.md` with the scene-002
  capability card (allocation, deploy/stow guards, holder-kind verification, clutter
  profile bounds) and adjust the v0.1 card only where wording said "six wrenches".
- [ ] T038 [P] Write `docs/decisions/002-expanded-workshop.md` (ADR): dual-Panda
  prefixing, hinged deploy mechanism, per-holder-kind verification tolerances, clutter
  distribution + parking, constitution amendment record, performance measurements.
- [ ] T039 [P] Update `AGENTS.md` contract: observable capability wording per scene
  ("scene's declared catalog…"), scene regeneration instruction for both XMLs, gates
  unchanged; update `docs/roadmap.md` (clutter baseline delivered; general planner
  still next).
- [ ] T040 Run the full gate suite per AGENTS.md (ruff check, ruff format --check,
  pytest, `scripts/verify.py` both scenes, `scripts/check_viewer.py` if OpenGL
  available) and execute `specs/002-expanded-workshop/quickstart.md` end-to-end;
  record results honestly in `docs/handoffs/` (local vs CI claims kept separate).

---

## Dependencies & Execution Order

### Phase Dependencies

- **Phase 1 (T001)**: None — must land first (governance gate).
- **Phase 2 (T002–T008)**: After T001. T002/T003/T004 parallel; T005 needs T002+T003;
  T006 needs T002+T005; T007 needs T006; T008 needs T007.
- **Phase 3 (US1, T009–T014)**: After Phase 2 checkpoint (001 green).
- **Phase 4 (US2, T015–T023)**: After Phase 2; needs T005 registry (002 manifest) and
  T006/T007 adapter/skills; parallelizable with Phase 3 except shared files
  (cli/display) — sequence T012/T013 before T020/T021.
- **Phase 5 (US3, T024–T030)**: After Phase 4 (scene 002 exists single-arm).
- **Phase 6 (US4, T031–T035)**: After Phase 4; benefits from Phase 5 (two-arm clutter)
  but is testable on arm-1-zone piles — if executed before Phase 5, restrict the
  clutter fixture seeds to the arm-1 zone.
- **Phase 7**: After all desired stories.

### User Story Dependencies

- **US1**: foundational only (menu lists what exists; 002 appears once US2 lands).
- **US2**: foundational only.
- **US3**: US2 (scene 002 composition).
- **US4**: US2 (catalog + parking strip); arm-2 zone piles additionally need US3.

### Parallel Opportunities

- T002, T003, T004 are fully parallel (new files).
- T009/T010 parallel with T012 (menu model + display vs CLI).
- T015, T016, T020, T022 parallel with T017 (different files).
- T028, T029 parallel with T030.

---

## Implementation Strategy

### MVP First (User Story 1 Only)

1. Phase 1 + Phase 2 → gates green with identical 001 behavior.
2. Phase 3 (US1) → menu ships; old demo selectable.
3. **STOP and VALIDATE** quickstart sections 1 and 5.

### Incremental Delivery

4. Phase 4 (US2) → expanded scene on one arm. Validate quickstart §2.
5. Phase 5 (US3) → deployable second arm. Validate SC-005/SC-006.
6. Phase 6 (US4) → clutter baseline. Validate quickstart §3/§4.
7. Phase 7 → docs, ADR, full gates, handoff.

### Notes

- Scene 001 regression is the hard gate after every phase: its behavior, report
  semantics, and verify.py sweep must stay green (FR-003/SC-002).
- Preserve failing seeds as regression cases at every phase (FR-016).
- No live-world pose writes outside reset/scratch at any phase (FR-019).
