# Mnehmos · Robotic Workshop

One fixed arm. Six scattered wrenches. One verified outcome.

A Python + MuJoCo demonstration in which a Franka Panda physically picks up six metric
combination wrenches and returns each to its assigned rack location. Wrenches move through
gravity, finger contact, and friction. Their final poses and contacts determine success.

![The actual MuJoCo demo after a verified cleanup](docs/demo.png)

## Run the demo

On this prepared Windows checkout, double-click **`Start Demo.cmd`**. Click **Start cleanup**
or press **Space**. The arm will put away all six tools; the panel tracks verified storage.

For a fresh checkout, install [uv](https://docs.astral.sh/uv/getting-started/installation/), then:

```powershell
uv sync --frozen --extra dev --extra video
uv run python scripts/run_demo.py
```

Requires Python 3.12+; uv can provision it. The interactive viewer and video export need an
OpenGL display/driver. Headless physics needs neither a window nor a GPU. All Panda assets
are bundled. Running the demo needs no network connection, API key, or model provider.

| Control | Action |
|---|---|
| Space / primary button | Start, pause, resume, or replay |
| N / New scattered scene | Next seed; cancels an active run and resets |
| R | Reset the same seed |
| X | Stop the active run |
| Drag / scroll | Orbit / zoom |
| C | Cycle perspective, overhead, and rack cameras, then **follow the action** (drag or scroll to take the camera back) |
| + / - | Change playback speed from 0.25× to 4× |
| S | Save the current rendered view to `artifacts/` |
| Escape | Close the viewer |

```powershell
# Reproducible cleanup; exit code 0 only when all six physically verify.
uv run python scripts/run_demo.py --headless --seed 42

# Replay a saved run's initial seed in the viewer.
uv run python scripts/run_demo.py --replay artifacts/run-42.json --start

# Export actual simulation frames and initial/final screenshots.
uv run --extra video python scripts/run_demo.py --seed 7 --record artifacts/cleanup.mp4 --speed 2
```

### Compare the two IK controllers

The default remains `baseline`. To try the learned joint weights on Windows, double-click
**Start Attention Demo.cmd** and choose a scene. The viewer title shows the controller.
To compare the same seed from a terminal, use these commands.

```powershell
uv run python scripts/run_demo.py --controller attention --scene 001 --seed 42 --start
uv run python scripts/run_demo.py --controller attention --scene 002 --seed 0 --headless
uv run python scripts/run_demo.py --controller baseline --scene 002 --seed 0 --headless
uv run python scripts/verify.py --controller attention
```

The last command runs the ten-seed single-arm regression and writes
`artifacts/attention/verification.json`. Headless and viewer attention reports have
distinct default names. Replay restores the recorded controller unless you explicitly
pass `--controller`. Reports predating this option default to the baseline.

The experimental option transfers two fitted attention coefficients from a planar
reaching experiment. Each iteration scores the seven joints by squared translational
Jacobian column length (meters normalized by 0.95 m) and position in the chain. The
exponentiated scores have mean one after normalization. For diagonal weights W the
step is `W Jᵀ (J W Jᵀ + 0.0004 I)⁻¹ e`. The workshop retains its six-component pose
error, orientation weighting, damping, update cap, joint limits and physical guards.
Only the relative joint weights transfer. Neither the planar gain nor its damping
is used. This is a weighted IK experiment, not a transformer trained on workshop tasks.
If all weighted seeds fail to converge, the solver retries those seeds once with
baseline weights. The JSON field `ik_fallbacks` counts successful uniform retries,
including feasibility probes. This recovered an otherwise unsolved arm 2 hover
pose on seed 0. A collision or failed physical action cannot trigger this retry.
Both modes use the same MuJoCo grasp, release, contact and settling checks.
In Scene 002 the attention controller additionally checks for 20 mm of planned
finger clearance from the wall while carrying another arm's tool. The existing
planner can then try a tucked route before moving. This guards against a wall
contact that stopped the original attention run at 33/37 on seed 0. The test
in `tests/integration/test_attention.py` preserves the failed pose.

### Multi-arm generalization benchmark

Run a shared 12-Panda relay on a perturbed workbench, with both controllers and no
solver fallback. Use the optional video extra to replay the recorded attention run.

```powershell
uv run python scripts/relay.py --arms 12 --shape jitter --seed 101 --rounds 3 --trace relay.npz
uv run --extra video python scripts/render_relay.py relay.npz relay.mp4
```

See the [experiment and results](docs/relay.md) for larger stations, spacing limits,
repeated handoffs and the distinction between local control and team scheduling.

### Scene 002 · two arms, 37 tools

A plain launch opens the scene menu; pick **Expanded workshop**, or go straight in:

```powershell
# Both arms work at the same time and hand tools across a two-spot pad.
uv run python scripts/run_demo.py --headless --scene 002 --seed 0

# The one-arm-at-a-time baseline for the same seed (for timing comparisons).
uv run python scripts/run_demo.py --headless --scene 002 --seed 0 --serial

# A sub-minute MP4 of a full cleanup (about 9 simulated minutes at 10x). The camera follows
# the action: wide opening, two-shots, side-on close-ups of handoffs and placements.
# Add --camera fixed to keep the establishing view throughout.
uv run --extra video python scripts/run_demo.py --scene 002 --seed 0 --speed 10 --record artifacts/demo-scene002.mp4
```

Arm 1 hangs metric wrenches on wall pegs, seats metric sockets on its rail, and lays levels
and pry bars in a tray. Arm 2 swings up from its pedestal and stores the SAE sets. Twelve
tools per seed spawn where only the other arm can reach; that arm carries them to the
handoff pad, and the storing arm collects them. The sidebar shows each arm's current action
and handoff progress (staged / stored / pad occupancy). The headless summary adds execution
mode, the share of motion time both arms moved at once, and handoffs stored/staged.

Status (local runs, not hosted CI): seeds 0 and 7 complete 37/37 with 12/12 handoffs;
simultaneity is 33–38 %, below the 40 % target, because the area around the pad is leased to
one arm at a time. Design and evidence: [ADR 004](docs/decisions/004-dual-arm-handoff.md),
[spec 004](specs/004-dual-arm-handoff/).

Reports include initial/final observations, action receipts, grasp evidence, physical state,
seed, versions, and failure reason. Viewer results go to `artifacts/viewer-latest.json`;
headless results use `artifacts/run-SEED.json`. Earlier reports are preserved in `artifacts/history/`.
`--report PATH` chooses a destination. Reset is the only live-world pose initialization boundary.

## What is implemented

- One fixed Menagerie Panda with a parallel gripper, tabletop, rack, and six wrenches:
  **8, 10, 12, 13, 14, 17 mm**.
- Seeded non-overlapping positions and orientations with reserved gripper clearance.
- Joint-limited IK, smooth servo motion, swept-path collision samples, runtime contact
  guards, bilateral grasp checks, and measured lift/placement verification.
- A baseline planner that observes again after every action.
- Simulator-independent semantic skills and strict JSON proposal validation for a future LLM.
- Native viewer, MP4 export, replayable JSON evidence, automated physical tests, and CI config.
- Actual Spec Kit **v1.0.6** project skills/templates, feature records, constitution, and a
  local adaptation of the engineering doctrine quoted in the supplied brief.

```python
from workshop.robotics.adapter import MujocoAdapter
from workshop.skills import Workshop

workshop = Workshop(MujocoAdapter(seed=7))
for wrench in workshop.get_misplaced_tools():
    workshop.pick(wrench.id)
    workshop.place(wrench.id, wrench.home_slot)
assert workshop.verify_complete()
```

`examples/wrench_cleanup/semantic_proposals.py` demonstrates the external proposal boundary.
Motion proposals require a fresh observation timestamp; wrong IDs, wrong slots, unexpected
fields, and raw joint commands are rejected. No model provider is connected in v0.1.

## Verification

```powershell
uv run --extra dev ruff check src tests scripts
uv run --extra dev ruff format --check src tests scripts
uv run --extra dev pytest -q
uv run python scripts/verify.py
uv run python scripts/check_viewer.py
```

The last command requires OpenGL and checks a real hidden GLFW window using the viewer's
input callbacks. CI runs physics without a display. Local results and limitations are in
[the v0.1 handoff](docs/handoffs/2026-09-13-v0.1.md); hosted CI has not been run here.

Success requires every released wrench to have the correct xyz, orientation, low velocity,
and rack support contact, including after a final settling interval. No weld constraints,
disabled tool gravity, kinematic object carrying, or planner-claimed completion.

## Scope and structure

This is a deliberately bounded simulation baseline. Simple primitive wrench geometry,
ideal state observation, tuned gripper friction, and a clear reachable spawn region are
explicit assumptions. It is not a general clutter planner or a calibrated hardware model.

`src/workshop/` separates world state, robot adapter, skills, planning, agent proposals,
run evidence, and presentation. `sim/` contains the scene, label assets, and pinned Panda.
`specs/001-hardmount-wrench-rack/` records the feature; `docs/` records architecture,
decisions, results, and the roadmap. The root `AGENTS.md` is the engineering contract.

Original code is MIT licensed. The Panda retains its Apache-2.0 license and per-file
SHA-256 provenance. See [third-party notices](THIRD_PARTY_NOTICES.md).

## Shared tool kitting

[Watch the 12-arm run](docs/Kitting.mp4) or [inspect the paired trials](docs/kitting.md).
Each bay needs its own metric wrench and torpedo level. Neighboring arms can cover
each other's work as orders open and robots leave service.

```sh
uv run python scripts/kitting.py --fixture --retire 3 --trace kits.npz
uv run --extra video python scripts/render_kitting.py kits.npz kits.mp4
uv run python scripts/kitting.py --arms 14 --shape jitter --seed 214 --retire 6 --learned
```

## FAB 01 • steel skid

[Watch four arms assemble a steel skid](docs/Fab-01.mp4) · [Animated preview](docs/Fab-01.gif) · [Process model and measurements](docs/fabrication.md)

```sh
uv run python scripts/fabricate.py --trace skid.npz --report skid.json
uv run --extra video python scripts/render_fab.py skid.npz skid.mp4
```

## FAB 02 • machine tooling

[Watch the updated fabrication cycle](docs/Fab-02.mp4) · [GIF](docs/Fab-02.gif) · [Design and test notes](docs/tooling.md)

Use `--tooled` to fit the plasma head, indexable MIG neck and contact-driven
socket. Leave it off to replay FAB 01 with its original geometry.

```sh
uv run python scripts/fabricate.py --tooled --trace tooling.npz --report tooling.json
uv run --extra video python scripts/render_fab.py tooling.npz tooling.mp4
uv run pytest -q tests/integration/test_fab.py
```

## D310 • parts-bin dolly line

[Watch the production line](docs/D310.mp4) · [Product and model notes](docs/d310/README.md) · [STEP assembly](docs/d310/D310.step)

Five arms make a rolling carrier for a removable bin. An indexed pallet takes
each unit through cutting and fit-up, welding, fastening and inspection.
The replay aligns the station traces and includes a deliberately seized wheel.

```sh
uv run python scripts/dolly_lot.py artifacts/d310
uv run --extra video python scripts/render_dolly.py artifacts/d310 D310.mp4
uv run pytest -q tests/integration/test_dolly.py tests/integration/test_fab.py
```

## Metal building portal

[Open the E40 study](docs/portal/) for the animated shop sequence, 3D steelwork,
angled cleat and measured bolt access checks. This is a separate CAD study.
