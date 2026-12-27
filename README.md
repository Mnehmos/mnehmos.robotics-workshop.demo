# Mnehmos · Robotic Workshop

**[Steel building erection](docs/recovery/README.md)** · [Watch the four-arm forklift recover a missed bolt pickup](docs/recovery/Retry.mp4)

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

### Dual-body tool-belt robot

![Two armored torsos on a reach forklift setting a roof beam](docs/dual-body.png)

One robot: two torsos on the forks of an extended-reach forklift. Each torso wears a tool belt and has two arms, and
each wrist is an attachment point that locks onto whatever it takes from the belt.

```powershell
uv run python scripts/run_dual_body.py                       # watch it
uv run python scripts/run_dual_body.py --headless --seeds 0 1 2
uv run python scripts/run_dual_body.py --roof 3              # set a roof beam by the ridge
uv run --extra video python scripts/run_dual_body.py --record artifacts/dual-body.mp4
```

It drives up, takes four beam clamps from its belts, lifts and carries a 224 kg W12x26 I-beam,
sets it down, then swaps to a driver and a hook and puts everything back. With
`--roof` it raises a roof beam on its boom, drives in between two frames, and sets it up to 5.83 m
high. Contact alone holds a tool to a wrist. Design, dimensions, and limits: [ADR 008](docs/decisions/008-dual-body-tool-belt.md).

### Metal building: first bay

![Two portal frames joined by roof beams, with the crane alongside](docs/first-bay.png)

A crane erects the first bay of a 40 ft wide metal building at full scale: four 655 kg
columns, two rafters joined on the ground and lifted at 1.3 t, and eight roof beams.

```powershell
uv run python scripts/erect_bay.py --report artifacts/erection.json
uv run python scripts/erect_bay.py --record artifacts/erection.npz
uv run --extra video python scripts/render_erection.py artifacts/erection.npz artifacts/first-bay.mp4
```

With `--robot`, the dual-body robot sets the left half of the roof from its forklift and drives
the bolts, while the crane feeds it beams and sets the right half:

![The robot on its forklift setting a roof beam between the frames](docs/first-bay-robot.png)

![Two drivers running bolts into the ends of a roof beam](docs/first-bay-bolting.png)

```powershell
uv run python scripts/erect_bay.py --robot --record artifacts/first-bay-robot.npz
```

Last come eight tension rods, an X in each side wall and roof slope. The robot hangs the left
wall's two rods and tightens them; the other six appear in place.

![The robot tightening both rods of the left wall, seen from inside the building](docs/first-bay-rods.png)

The film ends with the same
push on the bay with and without them; `--part bracing` renders only that part.

![Side by side: the bay leaning without rods and upright with them](docs/first-bay-bracing.png)

Clamps hold the steel by contact, column feet drop over real anchor bolts, and a joint is
bolted only where the measured holes line up. Weights, order of work, and limits:
[ADR 009](docs/decisions/009-first-bay-erection.md).

## Assembly experiments

[Loose hardware](docs/joint/) shows two opposed grippers moving a parts drawer and fitting
individual bolt and nut pairs. [Roof placement](docs/bay/) shows the four-arm reach
forklift loading and seating four beams. These experiments run separately.

```powershell
uv run --extra video python scripts/run_loose.py --pairs 4 --record artifacts/joint.mp4
uv run python scripts/run_loose.py --pairs 16
uv run python scripts/run_dual_body.py --bay --headless
```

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
