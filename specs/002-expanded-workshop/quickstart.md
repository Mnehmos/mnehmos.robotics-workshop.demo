# Quickstart: Expanded multi-scene workshop

Phase 1 validation guide. Prerequisites: Python 3.12+, uv, OpenGL for the viewer
(headless runs need neither window nor GPU).

## Setup

```powershell
uv sync --frozen --extra dev --extra video
```

## Validate the feature end-to-end

**1 · The menu keeps the old demo selectable (P1)**

```powershell
uv run python scripts/run_demo.py --list-scenes
uv run python scripts/run_demo.py --scene 001 --headless --seed 42
```

Expect: two scenes listed; scene 001 exits 0 with `6/6 stored` — the v0.1 acceptance
unchanged. Interactively, the launch menu lists both scenes; Up/Down + Enter starts
one; `M` returns to the menu after a run.

**2 · Full catalog, varied storage, both arms (P2 + P3)**

```powershell
uv run python scripts/run_demo.py --scene 002 --headless --seed 7
```

Expect: deploy receipt for `arm2` (swivel-up verified), then a cleanup that verifies
all 33 tools — 12 metric wrenches on wall pegs, 9 SAE wrenches in bench slots, 12
sockets on rail posts. Exit 0 only when every holder-kind verification passes after
settling. The report (`artifacts/run-002-7.json`) records scene, deploy receipts, and
per-action states.

**3 · Clutter sifting baseline (P4)**

```powershell
uv run python scripts/run_demo.py --scene 002 --clutter --headless --seed 11
```

Expect: overlapping piles at start; receipts show `park` actions moving blockers
before picking blocked targets; final verification requires all tools stored. A seed
that cannot be resolved must exit 1 with an honest failure report whose seed replays
identically (regression case).

**4 · Physical regression sweep (motion gate)**

```powershell
uv run python scripts/verify.py                       # scene 001, 10 seeds (unchanged)
uv run python scripts/verify.py --scene 002           # declared 3-seed sweep
uv run python scripts/verify.py --scene 002 --clutter # honest outcomes preserved
```

**5 · Full gate suite**

```powershell
uv run --extra dev ruff check src tests scripts
uv run --extra dev ruff format --check src tests scripts
uv run --extra dev pytest -q
uv run python scripts/check_viewer.py   # needs OpenGL
```

## What "verified" means here

Exactly the constitution's rule: a tool counts as stored only when its physical pose,
orientation, and supporting contact pass the holder-kind predicate after settling —
never because a planner or receipt said so. Deploy counts only when the hinge is at
the working angle, stationary, with zero unintended contacts. See
[contracts/semantic-actions.md](contracts/semantic-actions.md) and
[data-model.md](data-model.md) for the boundaries.
