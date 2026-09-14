# Implementation Plan: Simultaneous dual-arm cleanup with handoffs

**Branch**: `004-dual-arm-handoff` | **Date**: 2026-09-13 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `/specs/004-dual-arm-handoff/spec.md`

## Summary

Make scene 002's full-catalog cleanup completable, then run it with both Pandas moving at
the same time and handing tools across through a shared staging pad.

1. **Storage and reach (P1).** Fix the defects measured by the isolated storage survey
   (15 of 37 tools storable today): the SAE bench rack declares 9 slots at only 2 positions,
   wall pegs are too short for the fingers to clear the wall, rail posts leave 0.5 mm radial
   clearance against ~6 mm of servo error, verification runs before a released tool stops
   swinging, the IK solver lacks a seed facing targets behind/beside the base, and spawn
   zones allow tools beyond reach or against the wall.
2. **Simultaneous motion (P2).** Motion becomes step-synchronized tasks (one task per arm,
   each yielding once per physics step) driven by a single stepping loop; the existing
   blocking API runs a single task so scene 001 stays bit-identical. Conflicts are
   prevented before motion by a time-synchronized swept check against the other arm's
   in-flight motion, plus an exclusive lease on the shared handoff zone; the live contact
   guard remains the last line of defence.
3. **Handoffs (P3).** A two-spot handoff pad sits where both reaches overlap (x = 0.72 m,
   spots at y = ±0.17 m, measured reachable by both arms). The scatter spawns a declared
   number of tools in the non-storing arm's region; a per-arm planner chooses
   collect-from-pad, direct-store, or stage-for-other-arm jobs, re-observing before every
   action and claiming tools and spots exclusively.
4. **Presentation (P4).** Sidebar shows each arm's current action and handoff progress; the
   report records per-arm motion intervals, handoffs, and the simultaneity ratio.

## Technical Context

**Language/Version**: Python 3.12 (uv-pinned)

**Primary Dependencies**: MuJoCo 3.13.0, NumPy, GLFW, Pillow; dev: pytest, ruff; video extra unchanged

**Storage**: Filesystem artifacts only — scene XMLs in `sim/scenes/`, run reports in `artifacts/`

**Testing**: pytest (unit / integration / scenarios, long runs `scenario`-marked),
`scripts/check_viewer.py` (OpenGL), new `scripts/survey_storage.py` (isolated per-tool storage)

**Target Platform**: Windows/Linux desktop viewer; headless physics everywhere

**Project Type**: Interactive simulation demo + importable library (`workshop.*`)

**Performance Goals**: Viewer ≥ 30 fps at 1× during the dual-arm run (SC-007); scene-002
physics currently 2.26× real time headless (resting step 0.88 ms). Full seeded dual-arm
cleanup budget: measure on first working run, target < 10 min wall headless per seed.

**Constraints**: MuJoCo owns physical truth; no welds, no live pose writes outside reset and
scratch data; vendored Panda byte-immutable; scene 001 seeded physics bit-identical;
deterministic execution (no threads — MuJoCo data is not shared across threads).

**Scale/Scope**: Scene 002 = 2 arms (1 deployable), 37 tools, 3 holder kinds + 1 handoff pad
(2 spots), clear scatter only (clutter out of scope).

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

| # | Principle | Status |
|---|-----------|--------|
| 1 | KISS: one observable capability | **Pass** — capability: "scene 002's catalog stored by two arms moving simultaneously, with handoffs through a staging pad." The scheduler and lease are the minimum needed for FR-005/FR-011; no general multi-robot framework. |
| 2 | Simulation owns physical truth | **Pass** — both arms are servoed in the same physics steps; staging/storage verified from contacts and poses; no animation-only state. |
| 3 | Model proposes, system verifies | **Pass** — every action (including `stage`) validates preconditions against a fresh observation and verifies the physical outcome before its receipt. |
| 4 | Typed capabilities | **Pass (narrow extension)** — adds internal `stage` and an arm-qualified `pick`; external proposal boundary unchanged; no joint arrays cross the boundary. |
| 5 | Reproducibility | **Pass** — scatter (incl. handoff selection) seeded; single-threaded step-synchronized execution is deterministic per seed; reports keep seed, mode, intervals. |
| 6 | Test physical outcomes | **Pass** — success stays "every catalog tool released, stable, in its holder"; staged tools never count. Scenario tests assert 37/37 on seeds 0, 1, 7. |
| 7 | Bounded scope, per scene | **Amendment required** — scene 002 bounds gain a handoff pad and simultaneous two-arm motion; the constitution's "33-tool" wording is already stale (feature 003 made it 37). Scene 001 bounds unchanged. |
| 8 | Repository is memory | **Pass** — ADR 004, spec supersession notes on 002, survey and failing seeds preserved. |
| 9 | Propose, validate, commit | **Pass** — gates below. |
| 10 | Physical portability | **Pass** — scheduler, preflight, and lease live in `robotics/`; the cooperative planner uses only the semantic task interface and observations. |

**Gates**: `uv run --extra dev ruff check src tests scripts`, `uv run --extra dev ruff format --check src tests scripts`,
`uv run --extra dev pytest`, `uv run python scripts/check_viewer.py`,
`uv run python scripts/export_scene.py` (regenerate XMLs), scene-001 seed-8 physics equality check.

**Post-design re-check (after Phase 1)**: unchanged — contracts keep the external boundary
closed; data model adds no raw simulator types; amendment scope limited to principle 7.

## Project Structure

### Documentation (this feature)

```text
specs/004-dual-arm-handoff/
├── plan.md              # This file
├── research.md          # Phase 0: decisions with measured evidence
├── data-model.md        # Phase 1: entities, validation, state transitions
├── quickstart.md        # Phase 1: validation guide
├── contracts/
│   ├── semantic-actions.md   # stage, arm-qualified pick, task execution semantics
│   └── run-report.md         # motion intervals, handoffs, simultaneity, mode
├── checklists/requirements.md
└── tasks.md             # Phase 2 ($speckit-tasks)
```

### Source Code (repository root)

```text
src/workshop/
├── world/
│   ├── models.py        # ScatterProfile.handoff_count; SceneManifest.pad; ToolState.staged;
│   │                    #   StagingSpot; WorkspaceState.pad
│   ├── catalog.py       # SAE rack: 9 distinct slots; PEG_Y/peg length; pad spots
│   └── layout.py        # seeded handoff selection: k tools spawn in the other arm's region
├── scenes.py            # scene 002 zones (reach + wall standoffs, band excluded), pad, handoff_count
├── robotics/
│   ├── scene.py         # handoff pad body; longer pegs; rail post clearance; rack base size
│   └── adapter.py       # step-synchronized tasks + stepping loop; per-arm phases; motion
│                        #   segments; synchronized preflight; zone lease; stage task;
│                        #   settle-before-verify; aimed IK seed; peg standoff; rail alignment
├── skills/api.py        # task (generator) variants of pick/place/stage/deploy/stow; arm-qualified
│                        #   pick; per-arm observation commit
├── planning/
│   ├── cleanup.py       # scene 001 planner (arm alternation reverted: single-arm only)
│   └── cooperative.py   # NEW: per-arm workers, DIRECT/STAGE/COLLECT jobs, claims, bounded wait
├── runner.py            # selects cooperative executor for multi-arm scenes; report additions
├── display.py           # per-arm action lines + handoff counts
├── viewer.py            # unchanged loop; phases per arm reach the sidebar
└── cli.py               # --serial (one arm moving at a time, for SC-005 comparison)
scripts/
└── survey_storage.py    # NEW: isolated per-tool storage survey (SC-006)
tests/
├── unit/                # test_cooperative_planner.py, test_expanded_layout.py (zones, handoff count)
├── integration/         # test_concurrency.py (sync stepping, sync preflight, lease, per-arm commit),
│                        #   test_handoff_pad.py (stage verification, staged never stored)
└── scenarios/           # test_dual_arm_cleanup.py (seeds 0, 1, 7: SC-001..SC-003, SC-005)
docs/decisions/004-dual-arm-handoff.md   # ADR
.specify/memory/constitution.md          # Amendment 2
```

**Structure Decision**: Single package preserved. Concurrency is a robotics-layer concern
(step ownership, collision checks, zone lease); job selection is a planning-layer concern
built only on the skills task interface. Scene 001 keeps its planner and blocking path.

## Complexity Tracking

| Violation | Why Needed | Simpler Alternative Rejected Because |
|-----------|------------|-------------------------------------|
| Principle 7 amendment (pad, simultaneous motion) | FR-005/FR-008/FR-011 are the requested capability. | Turn-taking was explicitly rejected by the operator; one arm cannot reach both storage sides. |
| Step-synchronized task scheduler | Two arms must advance in the same physics steps deterministically. | Threads break determinism and MuJoCo data safety; alternating whole actions is turn-taking. |
| Time-synchronized preflight + zone lease | Swept checks against a *static* other arm miss conflicts with its in-flight motion. | Live contact guard alone would fail runs after contact instead of preventing it. |
