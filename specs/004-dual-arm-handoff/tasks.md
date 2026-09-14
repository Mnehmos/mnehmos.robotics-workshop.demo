---

description: "Task list for feature 004: simultaneous dual-arm cleanup with handoffs"
---

# Tasks: Simultaneous dual-arm cleanup with handoffs

**Input**: Design documents from `/specs/004-dual-arm-handoff/`

**Prerequisites**: plan.md, spec.md, research.md, data-model.md, contracts/, quickstart.md

**Tests**: Included. The spec's success criteria (SC-001 to SC-008) and the constitution's
"test physical outcomes" principle require physical outcome tests; the plan lists them.

**Organization**: Tasks are grouped by user story so each story can be implemented and
verified independently.

## Format: `[ID] [P?] [Story] Description`

- **[P]**: Can run in parallel (different files, no dependencies)
- **[Story]**: Which user story this task belongs to (US1–US4)
- Paths are repository-relative (single project: `src/workshop/`, `tests/`, `scripts/`)

---

## Phase 1: Setup (Shared Infrastructure)

**Purpose**: Governance records and measurement tools used by every later phase

- [X] T001 Add supersession notes pointing to spec 004 in specs/002-expanded-workshop/spec.md (overlap-zone serialization edge case and requirement) and specs/002-expanded-workshop/research.md (R5 "dynamic handoffs … out of scope; parallel motion …")
- [X] T002 [P] Add Amendment 2 to .specify/memory/constitution.md: principle 7 scene-002 bounds gain a two-spot handoff pad and simultaneous two-arm motion, catalog wording becomes 37 tools; record behavior change, affected verification, and compatibility (scene 001 unchanged)
- [X] T003 [P] Create the scene-001 physics baseline guard tests/integration/test_scene001_baseline.py plus fixture tests/fixtures/scene001_seed8_final.json (final qpos/qvel/ctrl, actions, checked segments from a seed-8 headless run captured before any engine change); test asserts exact equality, marked `scenario`
- [X] T004 [P] Create scripts/survey_storage.py: for `--scene 002 --seed N`, store each catalog tool in isolation from its spawn pose (deploying arm 2 when needed), print per-tool stage/outcome and a `K/37 stored in isolation` summary, write artifacts/survey-002-SEED.json

---

## Phase 2: Foundational (Blocking Prerequisites)

**Purpose**: Step-synchronized motion engine that every story builds on, with scene 001 bit-identical

**⚠️ CRITICAL**: No user story work can begin until this phase is complete

- [X] T005 Refactor physics stepping in src/workshop/robotics/adapter.py into a single `_step(notify)` (cancel check, `mj_step`, finiteness, contact guard and display hook every 5 steps) and task forms `_settle_task`, `_move_task`, `_servo_task`, `_swing_task` that set only their own actuators and yield once per physics step; `settle`, `move`, `_servo_joints`, `_swing_arm` become single-task runners preserving today's exact step order and step counts (`math.ceil(seconds / timestep)`)
- [X] T006 Convert pick, place, `_place_on_peg`, park, deploy_arm, stow_arm in src/workshop/robotics/adapter.py into task forms (`pick_task`, `place_task`, …) with the blocking methods delegating to a single-task runner (depends on T005)
- [X] T007 Add per-arm phase text in src/workshop/robotics/adapter.py: `arm_phases[arm_id]` set by tasks; `phase` composes them (exactly the old text when only one arm has a phase; `ARM1 … | ARM2 …` otherwise); runner-set phases still work (depends on T006)
- [X] T008 Add per-arm observation commit in src/workshop/robotics/adapter.py: `observe(commit=True|False|arm_id)` commits all arms, none, or only the named arm; update the `RobotAdapter` protocol in src/workshop/skills/api.py
- [X] T009 Record motion segments in src/workshop/robotics/adapter.py: every move/servo/swing registers `(arm_id, t_start, t_end, q_start, q_end)`; expose merged per-arm `motion_intervals` (depends on T005)
- [X] T010 Run the scene-001 compatibility gate: tests/integration/test_scene001_baseline.py, tests/scenarios/test_wrench_cleanup.py, and the full `uv run --extra dev pytest -q`; fix any drift before continuing (depends on T003, T005–T009)

**Checkpoint**: Engine ready; scene 001 identical; user stories can begin

---

## Phase 3: User Story 1 - The expanded workshop gets fully cleaned up (Priority: P1) 🎯 MVP

**Goal**: Every scene-002 catalog tool is storable, and a seeded cleanup finishes 37/37 (one arm moving at a time is acceptable for this story)

**Independent Test**: `uv run python scripts/survey_storage.py --scene 002 --seed 7` reports 37/37, and `uv run python scripts/run_demo.py --scene 002 --headless --seed 7` reports `COMPLETE … 37/37 stored`

### Tests for User Story 1

- [X] T011 [P] [US1] Create tests/unit/test_expanded_catalog.py: every scene-002 holder has a distinct position; the 9 SAE bench slots do not overlap (pitch ≥ 0.066 m); wall pegs protrude ≥ 0.070 m from the wall face; rail post radial clearance to the socket bore is 0.0015 m
- [X] T012 [P] [US1] Create tests/integration/test_storage_reliability.py: a released swinging wrench on its peg verifies within the 1.5 s settle window; IK solves the four measured near-base hover poses ((−0.3103, −0.101, 0.24), (−0.3536, 0.0764, 0.24), (−0.37, −0.02, 0.24) for arm 1) with the aimed seed; pick falls back to yaw + π when only that yaw solves

### Implementation for User Story 1

- [X] T013 [P] [US1] Replace the two-position SAE slots in src/workshop/world/catalog.py with 9 distinct slots in one column along y at x = 1.10 m, pitch 0.068 m; widen the rack base in src/workshop/robotics/scene.py `_sae_rack` and the rack exclusion rectangle in src/workshop/scenes.py
- [X] T014 [P] [US1] Lengthen wall pegs: `PEG_Y = -0.530` in src/workshop/world/catalog.py, peg half-length 0.045 in src/workshop/robotics/scene.py, wall-peg verification y tolerance ±0.040 in src/workshop/robotics/adapter.py
- [X] T015 [US1] Add the stand-off waypoint (0.25 m out from the wall at seat height, then hover, then insert) to the peg placement task in src/workshop/robotics/adapter.py (depends on T006, T014)
- [X] T016 [P] [US1] Set socket-to-post radial clearance to 1.5 mm in src/workshop/robotics/scene.py (`_rails` post radius relative to the `_socket_body` bore)
- [X] T017 [US1] Add rail-post alignment in the place task in src/workshop/robotics/adapter.py: pause above the post, measure socket xy against the post, correct up to 4 times to ≤ 1 mm, then lower and release; honest MotionError otherwise (depends on T006, T016)
- [X] T018 [US1] Add a bounded settle-before-verify helper (≤ 1.5 s, checks every 0.05 s) in src/workshop/robotics/adapter.py and use it in bench/rail place and peg placement before raising (depends on T006)
- [X] T019 [US1] Append a HOME seed rotated to face the target (joint 1 = target azimuth in the arm base frame) to `solve_ik` in src/workshop/robotics/adapter.py, after the existing seeds so earlier solutions are unchanged
- [X] T020 [US1] Redefine scene-002 spawn zones in src/workshop/scenes.py: arm-1 reach 0.36–0.76 m, arm-2 reach 0.32–0.76 m, wall standoff (exclude y < −0.42 m where x < 0.95 m), lease band x ∈ [0.60, 0.84] and future pad area excluded; update tests/unit/test_expanded_layout.py so seeds 0–5 and 7 still sample valid layouts (depends on T013)
- [X] T021 [US1] Regenerate sim/scenes/expanded_workshop.xml and confirm sim/scenes/wrench_bench.xml is byte-identical via `uv run python scripts/export_scene.py` (depends on T013, T014, T016)
- [X] T022 [US1] Run `uv run python scripts/survey_storage.py --scene 002 --seed 7` until 37/37; record the result and any residual failure analysis in specs/004-dual-arm-handoff/research.md (depends on T004, T013–T021)
- [ ] T023 [US1] Run the serial scene-002 cleanup for seeds 0, 1, 7 (`scripts/run_demo.py --scene 002 --headless --seed N`) to 37/37; preserve any failing seed report under artifacts/ and fix or record it (depends on T022)

**Checkpoint**: Scene 002 completes a full cleanup; MVP demonstrable

---

## Phase 4: User Story 2 - Both arms work at the same time (Priority: P2)

**Goal**: Both arms execute motions in the same simulated time with conflict prevention, and the cleanup completes faster than one arm at a time

**Independent Test**: A seeded scene-002 run completes 37/37 with `simultaneity ≥ 0.40` in its report, zero rejected contacts, and a shorter simulated time than the `--serial` run of the same seed

### Tests for User Story 2

- [X] T024 [P] [US2] Create tests/integration/test_concurrency.py: two arm tasks advance within the same physics steps; a segment crossing the other arm's in-flight segment is declined by synchronized preflight; the zone lease admits one arm at a time; committing arm 1 never alters arm 2's grasp bookkeeping; an exception in one task stops both with both arms holding position
- [X] T025 [P] [US2] Create tests/unit/test_cooperative_planner.py with a fake adapter/world: DIRECT jobs claim tools exclusively; an arm with no job waits; no progress for 20 s simulated raises an honest failure; serial mode never runs two motions at once

### Implementation for User Story 2

- [X] T026 [US2] Implement the multi-task stepping loop `run_tasks({arm_id: task}, serial=False)` in src/workshop/robotics/adapter.py: advance every active task then step physics once; on any exception stop all tasks and hold position; in serial mode only one task may be mid-motion (depends on T005, T006)
- [X] T027 [US2] Implement time-synchronized swept preflight in src/workshop/robotics/adapter.py: sample the shared timeline for the new segment and the other arm's in-flight segment (holding its end pose afterwards), carrying both arms' held tools; single-arm checks keep today's sampling (depends on T009, T026)
- [X] T028 [US2] Implement the shared-zone lease in src/workshop/robotics/adapter.py: acquire before any waypoint inside the band `(0.60, 0.84)`, wait holding position while held by the other arm, release after the arm retreats out of the band (depends on T026)
- [X] T029 [US2] Add task variants to src/workshop/skills/api.py: `pick_task(tool_id, arm_id=None)`, `place_task`, `deploy_arm_task`, `stow_arm_task` with the same preconditions as the blocking actions, per-arm observation commit, and receipts on completion (depends on T006, T008)
- [X] T030 [US2] Create src/workshop/planning/cooperative.py: one worker per arm re-observing before each action, DIRECT jobs with exclusive claims, arm 2 deploying while arm 1 works, stow at the end, bounded 20 s no-progress failure, `serial` option (depends on T026–T029)
- [X] T031 [US2] Revert the arm-alternation change in src/workshop/planning/cleanup.py (single-arm planner); route multi-arm scenes to the cooperative executor in src/workshop/runner.py; add report schema v3 fields `execution_mode`, `motion_intervals`, `simultaneity` per contracts/run-report.md (depends on T030)
- [X] T032 [US2] Add `--serial` to src/workshop/cli.py (exit 2 for single-arm scenes) and append `simultaneity P%` to the headless summary line for multi-arm scenes (depends on T031)
- [X] T033 [US2] Validate with scripts/run_demo.py: seed-7 simultaneous run completes 37/37 with reported simultaneity; the `--serial` run of seed 7 completes; compare simulated times in artifacts/run-002-7.json (depends on T031, T032)

**Checkpoint**: Both arms move simultaneously; US1 still holds

---

## Phase 5: User Story 3 - Tools one arm cannot store are handed off (Priority: P3)

**Goal**: A declared number of tools spawn only within the non-storing arm's reach and pass through the staging pad

**Independent Test**: Seeds 0, 1, 7 each complete 37/37 with ≥ 8 handoffs recorded in the report (`tests/scenarios/test_dual_arm_cleanup.py`)

### Tests for User Story 3

- [X] T034 [P] [US3] Create tests/integration/test_handoff_pad.py: staging a held tool on a free reserved spot verifies (pad support, ≤ 0.020 m from spot, flat/upright, at rest); a staged tool is never `stored`; staging onto an occupied or other-arm-reserved spot, or without the lease, is rejected
- [X] T035 [P] [US3] Extend tests/unit/test_expanded_layout.py: exactly `handoff_count` (12) tools spawn in the non-storing arm's region per seed; selection and poses are reproducible; every pose lies in a legal region of the arm that will pick it
- [ ] T036 [US3] Create tests/scenarios/test_dual_arm_cleanup.py (marked `scenario`): seeds 0, 1, 7 complete 37/37, remain verified after 1 s settle, record ≥ 8 handoffs, `simultaneity ≥ 0.40`, no rejected contacts; seed 7 simultaneous simulated time ≤ 70% of its `--serial` run

### Implementation for User Story 3

- [X] T037 [P] [US3] Extend src/workshop/world/models.py: `StagingSpot`, `HandoffPad` (`SceneManifest.pad`, default `None`), `ScatterProfile.handoff_count` (default 0), `ToolState.staged` and `claimed_by`, `WorkspaceState.pad` and `arm_phases` per data-model.md
- [X] T038 [US3] Declare the scene-002 pad in src/workshop/world/catalog.py and src/workshop/scenes.py: body `handoff_pad`, spots `pad_left` (0.72, −0.17) and `pad_right` (0.72, +0.17) at top z 0.012 with yaw ±π/2, `zone_x = (0.60, 0.84)`, `handoff_count = 12` (depends on T037)
- [X] T039 [P] [US3] Build the `handoff_pad` body with spot markings in src/workshop/robotics/scene.py (collides with tools and robots; ring segments rest on it) (depends on T038)
- [X] T040 [US3] Implement seeded handoff selection in src/workshop/world/layout.py `sample_scatter`: choose exactly `handoff_count` tools to spawn in the other arm's region, the rest in their storing arm's region (depends on T037, T038)
- [X] T041 [US3] Implement `stage_task` with staging verification and pad occupancy observation (`ToolState.staged`, `WorkspaceState.pad`) in src/workshop/robotics/adapter.py, using the lease (depends on T026, T028, T037, T039)
- [X] T042 [US3] Add `stage_task(tool_id, spot_id)` and arm-qualified pick reach validation to src/workshop/skills/api.py per contracts/semantic-actions.md (depends on T029, T041)
- [X] T043 [US3] Add STAGE and COLLECT jobs to src/workshop/planning/cooperative.py: priorities COLLECT > DIRECT > STAGE, spot reservation, handoff events (depends on T030, T042)
- [X] T044 [US3] Add `handoffs` to the report in src/workshop/runner.py and `handoffs N` to the headless summary in src/workshop/cli.py (depends on T043)
- [ ] T045 [US3] Validate quickstart §3–4 for seeds 0, 1, 7; preserve any failing seed report as a regression case and record it in specs/004-dual-arm-handoff/research.md (depends on T036, T044)

**Checkpoint**: Full cooperative cleanup with handoffs on all demonstration seeds

---

## Phase 6: User Story 4 - The audience can see what each arm is doing (Priority: P4)

**Goal**: The viewer shows per-arm actions and handoff progress at a smooth frame rate

**Independent Test**: Launch the viewer on scene 002 and run: two independent ARM action lines and handoff counts update; profiled frame rate ≥ 30 fps at 1×

- [X] T046 [US4] Show ARM 1 / ARM 2 current actions and handoff progress (staged, collected, pad occupancy) in the sidebar in src/workshop/display.py using `WorkspaceState.arm_phases` and `pad` (depends on T037, T043)
- [X] T047 [US4] Extend scripts/check_viewer.py with a short scene-002 check: both arms move during a rendered run, pause freezes both, cancel stops both (depends on T031, T046)
- [ ] T048 [US4] Add `--scene` live-run profiling to scripts/profile_viewer.py and confirm ≥ 30 fps at 1× during the dual-arm run on the reference machine; record the numbers in specs/004-dual-arm-handoff/research.md (depends on T046)

**Checkpoint**: Demo-ready

---

## Phase 7: Polish & Cross-Cutting Concerns

- [X] T049 [P] Write docs/decisions/004-dual-arm-handoff.md (ADR: step-synchronized tasks, synchronized preflight + lease, pad placement evidence, storage fixes, supersession of spec 002 serialization)
- [X] T050 [P] Update README.md: scene 002 simultaneous arms, handoffs, `--serial`, sidebar reading
- [ ] T051 [P] Update docs/handoffs/2026-09-13-expanded-workshop-wip.md: mark resolved items (record key, menu, storage blockers) and link spec 004 status
- [X] T052 [P] Update AGENTS.md: per-scene capability wording and the rule that observation commits are per arm and displays never commit
- [ ] T053 Run all gates and quickstart §1–6 (`ruff check`, `ruff format --check`, `pytest`, `scripts/check_viewer.py`, `scripts/export_scene.py`); record results and claims scope (local only) in docs/handoffs/

---

## Dependencies & Execution Order

### Phase Dependencies

- **Setup (Phase 1)**: No dependencies. T003 must capture the baseline before T005 starts.
- **Foundational (Phase 2)**: Depends on Setup; blocks all stories.
- **US1 (Phase 3)**: Depends on Foundational. MVP.
- **US2 (Phase 4)**: Depends on Foundational; validation (T033) assumes US1's storage fixes.
- **US3 (Phase 5)**: Depends on US2's stepping loop, lease, and cooperative planner (T026–T030).
- **US4 (Phase 6)**: Depends on US3's pad observation (T037, T043).
- **Polish (Phase 7)**: After the desired stories.

### User Story Dependencies

- **US1 (P1)**: Independent after Foundational.
- **US2 (P2)**: Independent of US1 for implementation; its full-run validation benefits from US1.
- **US3 (P3)**: Builds on US2 execution infrastructure; handoff verification is independently testable (T034).
- **US4 (P4)**: Presentation of US2/US3.

### Within Each User Story

- Tests first where listed; models before services; adapter tasks before skills tasks before planner; validation last.
- Tasks touching src/workshop/robotics/adapter.py run sequentially (same file).

### Parallel Opportunities

- Setup: T002, T003, T004.
- US1: T011, T012 (tests); T013, T014, T016 (different files).
- US2: T024, T025 (tests).
- US3: T034, T035 (tests); T037 with T039 after T038.
- Polish: T049–T052.

---

## Parallel Example: User Story 1

```text
Task: "Create tests/unit/test_expanded_catalog.py (distinct holders, slot pitch, peg protrusion, rail clearance)"
Task: "Create tests/integration/test_storage_reliability.py (settle window, aimed seed, yaw + pi)"
Task: "Replace SAE slots in src/workshop/world/catalog.py and widen the rack in scene.py/scenes.py"
Task: "Set socket-to-post clearance to 1.5 mm in src/workshop/robotics/scene.py"
```

---

## Implementation Strategy

### MVP First (User Story 1)

1. Phase 1 Setup (baseline guard before touching the engine).
2. Phase 2 Foundational (scene 001 identical).
3. Phase 3 US1 → survey 37/37 and serial 37/37 on seeds 0, 1, 7 → demo.

### Incremental Delivery

1. US2: simultaneous motion with simultaneity evidence.
2. US3: handoffs through the pad; scenario tests for SC-001..SC-005.
3. US4: sidebar and frame-rate confirmation.
4. Polish: ADR, README, handoff doc, gates.

---

## Notes

- Feature 003 (tool booth) is edited concurrently in scene-002 files (catalog.py, scene.py, scenes.py, display.py, viewer.py): check file modification times before large edits and re-read before editing.
- Physics changes require physical outcome evidence; preserve failing seeds as regression cases.
- Scene 001 equality (T003/T010) is the compatibility contract for every engine change.
