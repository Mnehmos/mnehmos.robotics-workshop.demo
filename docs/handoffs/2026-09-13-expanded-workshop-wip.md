# Expanded workshop · current WIP handoff

Updated 2026-09-13 from the live tree. This replaces the earlier handoff plus addendum;
it is the single current handoff for features 002 and 003. Historical evidence is labeled
below. The former text is preserved only in the gitignored audit artifacts.

## Current state

Scene 001 remains the six-wrench baseline. Scene 002 contains **37 tools**: 12 metric
wrenches, 9 SAE wrenches, 6 metric sockets, 6 SAE sockets, 2 torpedo levels, and 2 pry bars.
The two scene catalogs total 43 entries. Scene 002 is an unverified preview; a complete
37-tool cleanup has not passed.

Implemented UI: the plain launch opens the navigable menu; scene and clutter entries
and the tool inspection booth are present; M returns to the menu. V arms recording for
the next run, then Space starts it. Recording writes `record-*.mp4` and finalizes when
the run ends. The sidebar error/status overlap is corrected. Display/recorder observation
uses `commit=False`, preserving grasp bookkeeping between semantic action boundaries;
scene-001 seed 8 is a regression scenario. These are built features, not open implementation
tasks. Some contract-level validation is still missing, as listed below.

The booth (`inspect.py`, `scripts/inspect_tools.py`) presents one tool at a time with
orbit/zoom, cycling, physical re-drop, dimensions, holder, hang offset, and emulated tag
identity. `E200-###` tags are declared metadata; no physical sensing is implemented.

## Verification during this refresh

- Before the sampler change: **45/45 pytest tests passed in 109.65 s**. Ruff lint and
  formatting were clean across `src`, `tests`, and `scripts` (40 formatted files).
- Combined suite after the sampler fix: **52/52 tests passed in 139.17 s**. Ruff lint
  and formatting passed across all 41 current Python files. The later camera change
  was checked by actual GLFW/OpenGL rendering; it changes presentation only.
- Original scene-002 clear sampler: seeds **0–5 each exceeded a 10-second audit timeout**.
  These are timeouts, not evidence that each exhausted the sampler's full retry budget.
  The preceding session separately reported seed 7 exhausting it after approximately 73 s.
- Root cause found in live code: the sampler walked catalog order, placing levels/pry
  bars after wrenches and sockets had fragmented the free space.
- **Applied fix:** `sample_scatter()` now reserves the largest physical/gripper footprints
  first, with stable ordering for ties, and returns poses in the original manifest order.
  No tools, spawn zones, reach bounds, or gripper clearance were removed or reduced.
  The scene-001 sampler is unchanged.
- An isolated ordering experiment packed all 37 tools on seeds 0–5 in 0.395–6.970 s;
  seed 7 packed in 2.373 s. The actual implementation then passed **7 new layout tests**
  for seeds 0–5 and 7, checking reproducibility, catalog completeness, owning-arm zone
  legality, reserved footprints, and non-overlap (`7 passed in 40.59 s`).
- A new scene-002 headless seed-7 run **loaded, deployed arm 2, and stored one tool**, then
  stopped honestly at an IK failure: `No legal IK solution for [0.7677, -0.0577, 0.24]`.
  This supersedes “scene 002 cannot load” for this seed. It does not establish a full run.
- A saved-state wall-placement diagnostic reproduced the finger/wall rejection in
  scratch preflight. Details and the model-compatibility limit are recorded below.
- Scene 002 now opens and renders through the actual viewer. Its default camera was
  behind the wall, hiding the holders; the overview and wall camera now face the front.
  The overview includes the entire stowed second arm. This is an initial-state visual
  check, not full motion/recording acceptance.

Evidence: `artifacts/layout-audit-20260913.json`,
`artifacts/layout-audit-20260913-largest-first.json`, and
`artifacts/run-002-7-layout-fixed.json`. The audit helper is
`artifacts/check_layout_handoff.py`. Timings include concurrent local checks and are not
isolated performance benchmarks.

## Blockers, in execution order

### 1. Validate admissible poses through the actual arm IK

Packing now succeeds on the tested seeds, but a non-overlapping footprint inside the
declared annulus is not proof of reachable approach and descent orientations. Seed 7
now exposes that distinction at the arm-2 approach above. Inspect the chosen grasp yaw,
the arm's mounting frame, IK initial configurations, joint limits, and swept path.
Preserve the seed; do not weaken joint/contact guards or exclude a named seed.

### 2. Repair overlapping SAE holder assignments

The live catalog currently assigns all nine SAE wrenches to **only two coordinates**:

- `(1.10, -0.17, 0.017)`: 1/4, 3/8, 1/2, 5/8, and 3/4-inch wrenches.
- `(1.10, +0.17, 0.017)`: 5/16, 7/16, 9/16, and 11/16-inch wrenches.

`catalog._sae_bench_slot()` varies only `index % 2`; `_sae_rack()` builds cradles from
those same coordinates. The supposed two-tier layout therefore has overlapping storage
targets. Give every wrench a distinct physical holder, update the occupied rack region,
and add catalog/geometry regression coverage before expecting full cleanup to pass.

### 3. Repair wall insertion using the measured grasp evidence

`artifacts/run-002-7.json` is a **historical 33-tool** run: 5 stored, 12 action receipts,
arm 1 holding `wrench_m8`, both arms working. It failed with
`left_finger / wall during Place wrench_m8` after 86.458 wall seconds.

Its final physics snapshot has 250 qpos values. The current 37-tool model has a different
state shape; do not load the old array into it blindly. Reconstruct the matching 33-tool
manifest or map named joints/tools when using this as a diagnostic initial state.

**The probe has now run.** `artifacts/probe_wall_placement.py` filters the manifest to the
historical 33 tool IDs, checks all qpos/qvel/ctrl shapes, restores the report only at an
explicit diagnostic initialization boundary, and then calls the current physical place
implementation. It retains all collision guards and records the first rejected sample.
Results are in `artifacts/wall-placement-probe-20260913.json`:

- The saved state has two finger contacts, TCP `(0.11981, -0.54687, 0.20712)` and tool
  centre `(0.12002, -0.53176, 0.18921)`.
- The replayed transfer succeeds. The insertion target computed from this measured
  grasp is `(0.11994, -0.56740, 0.21902)`.
- The guard rejects **scratch preflight**, at joint-path fraction **11/12**, with the
  TCP near `(0.12161, -0.55927, 0.22003)` and fingertip/panel penetration about 7.77 mm.
  The intended endpoint itself also has finger/wall penetration (up to 16.78 mm).

Thus a nominal 25 mm clearance calculation does not describe the target generated from
this saved grasp. Compare the actual tool/TCP relative orientation and ring alignment
against that nominal calculation before changing wall spacing or an IK seed. This is a
reproduction with the **current composer and a shape-compatible historical catalog**;
the old report has no complete model hash, so it is not claimed as an exact historical
physics replay or as the root cause of every wall-placement failure.

Current `_place_on_peg()` seats at holder y + 0.012 m, uses the declared hang offset,
corrects the measured ring centre up to four times at 1.5 mm tolerance, opens the fingers,
then lifts/withdraws. The earlier nominal geometric check found about 25 mm of clearance;
the diagnostic above now establishes a collision for the target generated from the
saved, imperfect grasp. Diagnose that difference rather than assuming either calculation
represents every insertion.

Do not blanket-allow finger/wall contact. The existing seating offset is an unverified
mitigation for this historical failure, not a demonstrated fix.

The newly supplied photo depicts a numbered wall-mounted **slotted support rail**, not
individual pegs through wrench rings. Using that design changes support geometry, insertion
motion, and storage verification. The user has been asked whether it should replace peg
storage; no rack redesign has been applied during this refresh.

### 4. Validate levels and pry bars physically

The four tools compile and have declared hang offsets, but successful pick-and-hang
outcomes have not been established. Inspect the hanging-hole geometry against the adjacent
beam/end-cap geometry; adding a ring does not itself subtract a bore from a solid body.
Verify a real clear hole and support contacts, plus graspability and release stability.

### 5. Complete and time the full scene

After reachability, distinct storage, and hanging are fixed, run all 37 tools through
cleanup and final arm-2 stow. Record elapsed time, each owning arm, bilateral grasps,
holder verification, final settling, and failures. The old 8–15 minute estimate came from
partial 33-tool runs and is not a current benchmark. Add the missing expanded and dual-arm
physical scenarios. Scene 001 must remain green.

### 6. Implement and validate clutter

The manifest, menu entry, blocker observations, `Workshop.park()`, adapter parking path,
and planner dispatch exist. **`sample_scatter()` still ignores `piles` and `depth`; clutter
currently produces a clear layout.** Parking has not been physically verified. Implement
the declared bounded piles, test reproducibility/depth and parking independently, then
run a clutter seed with honest replayable success/failure. Do not label the clutter
capability complete because its menu entry exists.

### 7. Inspect rendering and finish documentation

The current 37-tool initial view was captured and inspected through the real GLFW viewer:
`artifacts/scene002-viewer-verified/snapshot-seed-7-ready.png`. `display.make_camera()` now
faces the front of the wall and frames the entire stowed arm. The wall-camera capture is
`artifacts/scene002-wall-camera-audit/snapshot-seed-7-ready.png`; it reveals **upside-down
wall labels**. Correct the label planes' texture orientation in the composer and inspect
them again. Remaining visual checks: arm deploy/stow in motion, interaction, and a recorded
run. Recheck the booth after any tool-geometry changes.

Update README, the architecture card, ADR 002, AGENTS per-scene wording, roadmap, feature
002 quickstart/catalog counts, and the constitution's now-stale 33-tool bound. Regenerate
both exported MJCF scenes after geometry changes. Extend `scripts/verify.py` with scene
and clutter selection; it remains scene-001-only. Feature 003 has a spec but no completed
physical acceptance evidence. `specs/002-expanded-workshop/tasks.md` now reconciles the
live implementation and missing tests; menu and recording implementation are checked,
with recording failure presentation/equivalence explicitly separated into T042.

## Existing evidence to preserve

Earlier sessions reported isolated physical successes for arm-2 deploy, metric and SAE
socket seating, one SAE bench placement, and metric wrench m10/m19 wall hanging. Those
are historical partial successes; they do not prove the current full catalog works.

Known earlier corrections worth retaining: explicit `type="box"` for tool collision
defaults; hollow socket geometry; socket open-gripper footprint reservation; measured
ring alignment; lift-before-withdraw; fallback IK seed. Investigate regressions from live
geometry rather than repeating the old diagnosis without evidence.

## Commands and repository state

```powershell
uv sync --frozen --extra dev --extra video
uv run python scripts/run_demo.py
uv run python scripts/run_demo.py --scene 001 --start
uv run python scripts/run_demo.py --scene 002 --headless --seed 7 --report artifacts/run-002-7-next.json
uv run --extra dev ruff check src tests scripts
uv run --extra dev ruff format --check src tests scripts
uv run --extra dev pytest -q
uv run python scripts/verify.py
```

All claims here are local. Hosted CI and hardware were not verified. The repository still
has no commits; all project files are untracked, so `git diff` alone cannot establish
what changed. Do not overwrite concurrent work or infer a baseline from branch names.

This refresh changed `world/layout.py` and the scene-002 camera in `display.py`, added
`tests/unit/test_expanded_layout.py`, reconciled feature-002 tasks, and rewrote this
existing handoff. It also produced gitignored diagnostic scripts, JSON evidence, and
viewer captures. The inspection, menu, recording, catalog, and previous adapter changes
came from the preceding sessions.
