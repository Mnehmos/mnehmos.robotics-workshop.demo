# Implementation Plan: Expanded multi-scene workshop

**Branch**: `002-expanded-workshop` | **Date**: 2026-09-13 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `/specs/002-expanded-workshop/spec.md`

## Summary

Ship a second demo scene ("002 · Expanded workshop") alongside the untouched v0.1 scene,
selected through a launch menu (viewer overlay + CLI flag). Scene 002 expands the bench,
adds wall-mounted wrench holders, a slotted SAE rack, socket rails, a 33-tool metric+SAE
catalog, and a second Panda on a hinged pedestal that starts stowed under the bench edge
and physically swivels up to working position at run start. A clutter scatter profile
seeds bounded overlapping piles; the planner re-observes, picks accessible tools first,
and relocates blockers to a reserved parking strip — the declared baseline toward the
future general clutter planner. All existing physics guards extend to both arms, all
storage types, and clutter mode.

## Technical Context

**Language/Version**: Python 3.12+ (uv-pinned)

**Primary Dependencies**: MuJoCo 3.13.0, NumPy, GLFW, Pillow (dev: pytest, ruff; video extra unchanged)

**Storage**: Filesystem artifacts only — scene XMLs in `sim/scenes/`, run reports in
`artifacts/`, label PNGs in `sim/assets/`

**Testing**: pytest (unit / integration / scenarios), `scripts/verify.py` seed sweeps,
`scripts/check_viewer.py` (needs OpenGL)

**Target Platform**: Windows/Linux desktop for the viewer; headless physics everywhere; hosted CI headless

**Project Type**: Interactive simulation demo + importable library (`workshop.*`)

**Performance Goals**: Scene 001 runtime unchanged. Scene 002 single-seed headless cleanup
completes within a declared wall-time budget (measure on first working run; target
< 15 min on the dev machine) so `pytest` scenarios and `verify.py` stay usable.

**Constraints**: Offline; no model provider; vendored Panda files byte-immutable (all
adaptation in `robotics/scene.py` at compose time); MuJoCo owns physical truth; live
pose writes only at reset/scratch.

**Scale/Scope**: 2 scenes; scene 002 = 33 tools, 3 storage types, 2 arms (1 deployable),
2 scatter profiles (clear, clutter); menu + CLI selection; report schema v2.

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

| # | Principle | Status |
|---|-----------|--------|
| 1 | KISS: one observable capability per milestone | **Pass** — 002's capability: "the declared catalog returned to correct varied storage by two arms, from clear or cluttered scatter." Menu/registry is minimal infrastructure for that capability, not speculative. |
| 2 | Simulation owns physical truth | Pass — deploy/stow are simulated hinge motions with physical verification; no animation-only state. |
| 3 | Model proposes, system verifies | Pass — JSON boundary extended, not bypassed (contracts/semantic-actions.md). |
| 4 | Typed capabilities | Pass — new capabilities are narrow (`deploy_arm`, `stow_arm`, `park` internal); no joint arrays cross the boundary. |
| 5 | Reproducibility | Pass — both scatter profiles seeded; labels regenerated deterministically; reports keep scene+seed. |
| 6 | Test physical outcomes | **Amendment required** — "six released, stable wrenches" becomes "every tool of the scene's declared catalog physically stored per its holder type." |
| 7 | Bounded scope | **Amendment required** — v0.1 bounds (one arm, one rack, six wrenches) lift to per-scene manifest bounds: scene 001 keeps v0.1 bounds; scene 002 = two arms (one deployable), 33 tools, 3 storage types, expanded bench + wall. Still no sensing, ROS, hardware, mobile robots, providers. |
| 8 | Repository is memory | Pass — ADR 002 + this spec record the expansion; failed clutter seeds become regression cases. |
| 9 | Propose, validate, commit | Pass — gates below unchanged in meaning. |
| 10 | Physical portability | Pass — skills/planning stay simulator-independent; all MuJoCo access stays in `robotics/`. |

**Gates**: `uv run ruff check src tests scripts`, `uv run ruff format --check src tests scripts`,
`uv run pytest`, `uv run python scripts/verify.py` (both scenes; motion change gate),
`uv run python scripts/export_scene.py` (regenerate XMLs).

## Project Structure

### Documentation (this feature)

```text
specs/002-expanded-workshop/
├── plan.md              # This file
├── research.md          # Phase 0 output
├── data-model.md        # Phase 1 output
├── quickstart.md        # Phase 1 output
├── contracts/           # Phase 1 output (semantic-actions.md, cli-and-reports.md)
└── tasks.md             # Phase 2 output ($speckit-tasks - NOT created by $speckit-plan)
```

### Source Code (repository root)

```text
src/workshop/
├── scenes.py            # NEW: SceneManifest definitions + registry (001, 002); selection API
├── world/
│   ├── models.py        # Generalized: ToolSpec/HolderSpec/StorageKind, ToolState, WorkspaceState
│   ├── catalog.py       # NEW: per-scene tool catalogs and holder layouts (data, not physics)
│   └── layout.py        # Seeded samplers: clear scatter + clutter piles + parking strips
├── robotics/
│   ├── panda.py         # NEW: load vendored panda.xml with a name prefix (dual inclusion)
│   ├── scene.py         # Composable MJCF builders: benches, wall+pegs, racks, rails,
│   │                    #   fixed arm, hinged pedestal arm, deploy actuator, cameras/statistic
│   └── adapter.py       # Multi-arm registry (qpos/ctrl/site/masks per arm), per-arm IK,
│                        #   workspace+allocation, deploy/stow motions, per-holder verification
├── skills/api.py        # Workshop: pick/place unchanged signature; + deploy_arm/stow_arm;
│   │                    #   per-arm occupancy; holder-kind-aware preconditions
├── planning/
│   ├── cleanup.py       # Re-observe loop generalized to any catalog + allocation
│   └── clutter.py       # NEW: accessibility check (SAT corridor), blocker selection, parking
├── runner.py            # Run records scene id, arm/deploy receipts; replay uses scene+seed
├── viewer.py            # Menu overlay state (Up/Down/Enter), M = exit to menu, scene rebuild
├── display.py           # Menu screen; sidebar driven by manifest (grouped progress for 33 tools)
└── cli.py               # --scene ID (default 001), --list-scenes, --clutter (scene 002)
scripts/
├── export_scene.py      # Write every registered scene XML
├── generate_labels.py   # Labels for all catalog sizes incl. SAE fractions
└── verify.py            # --scene sweep; 001 seed set unchanged
sim/scenes/
├── wrench_bench.xml        # scene 001 (regenerated; behavior identical)
└── expanded_workshop.xml   # scene 002
tests/
├── unit/                # catalog integrity, samplers (clear/clutter reproducibility, bounds),
│   │                    #   menu model, dual-Panda name prefixing
├── integration/         # scene compile (both), deploy preflight/verification, holder
│   │                    #   predicates, allocation determinism, guards with arm stowed
└── scenarios/           # 001 seed-42 compat; 002 declared-seed full cleanup; clutter honest
│                        #   failure preserves seed (slow-marked where needed)
```

**Structure Decision**: Single-package layout preserved (`src/workshop/`); new modules
follow the existing layer boundaries — `world` = data, `robotics` = the only MuJoCo owner,
`skills` = simulator-independent capabilities, `planning` = deterministic policy,
`viewer/display/cli` = presentation. `scenes.py` is the new composition root that binds a
manifest to builder + catalog + sampler + planner profile.

## Complexity Tracking

> **Fill ONLY if Constitution Check has violations that must be justified**

| Violation | Why Needed | Simpler Alternative Rejected Because |
|-----------|------------|-------------------------------------|
| Principle 7 (multiple arms, larger area, 33-tool catalog) | The feature *is* the expansion: area beyond one arm's reach requires a second arm; "full sets" require the catalog. | A single-arm scene cannot cover the expanded area or wall; shrinking to six tools would not deliver "full US + metric sets + sockets". Amendment (not silent break): principle 7 becomes per-scene manifest bounds, recorded in the constitution and ADR 002. |
| Principle 6 ("six wrenches" wording) | Verification language must match per-scene catalogs. | Keeping the literal "six" would make scene 002's success undefined. |
| Dual inclusion of the vendored Panda (name prefixing at compose time) | Two arms need two robot instances; the vendor files must stay byte-immutable. | Editing/mesh-renaming vendor files violates the contract; a different second robot adds unvetted assets. In-memory prefixing keeps provenance intact and is compile-checked by MuJoCo name resolution. |
