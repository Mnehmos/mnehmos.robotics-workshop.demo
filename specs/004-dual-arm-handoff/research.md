# Research: Simultaneous dual-arm cleanup with handoffs

Phase 0 output. Each entry: Decision / Rationale / Alternatives considered. Evidence was
measured locally on 2026-09-13 (MuJoCo 3.13.0, scene 002 seed 7) unless noted.

## R1 · Why the current cleanup cannot finish (evidence)

Isolated survey (each tool picked and stored alone from the seed-7 scatter): **15/37**.
Failure groups and root causes from instrumented probes:

| Group | Tools | Root cause (measured) |
|-------|-------|-----------------------|
| Pick IK | wrench_sae_quarter, wrench_sae_nine_sixteenths, wrench_m19, level_230, pry_bar_200 | Solver asked for one of two equivalent wrist yaws; poses behind/beside arm 1's base need a seed facing the target; pry_bar_200 spawned 0.816 m from arm 1 (beyond reach) |
| Wall collision while hanging | wrench_m8/m9/m14/m17, level_300, pry_bar_260 | Pegs protrude 45 mm: fingertips reach the wall face (−0.561) while seating; transfer sweeps through a neighbouring peg (`peg_wall_m19 / hand`) |
| Hang verified too early | wrench_m10, wrench_m12 | Wrench still swinging (0.039 m/s); verifies after +0.7 s settle |
| SAE bench rack | 6 of 7 SAE wrenches | Catalog bug: 9 slots declared at only 2 positions (1.10, ±0.17); wrench rests on another slot's end stop (8 mm high). Identical before the ring-collision change. |
| Arm 2 hits wall | socket_sae_half, wrench_sae_seven_sixteenths | Spawn zone allows tools at y = −0.552 (wall face −0.56) |
| SAE rail sockets | socket_sae_seven/nine_sixteenths | Lands 5.6 mm off post centre; radial clearance 0.5 mm; socket tilts on post rim |

## R2 · Concurrency model

**Decision**: Step-synchronized tasks. Every motion primitive (`move`, `settle`, servo,
hinge swing) and every action (pick, place, stage, deploy, stow) gets a task form that sets
its own arm's actuators and **yields once per physics step**; a single stepping loop calls
`next()` on each active task and then performs exactly one physics step with the existing
per-step duties (cancel check, finiteness check, contact guard every 5 steps, display hook).
The existing blocking methods run a single task through the same loop.

**Rationale**: Deterministic, single-threaded, and it keeps MuJoCo's data in one owner.
Wrapping the blocking API as a one-task loop preserves the exact order "set ctrl → step"
used today, so scene 001's seeded physics stays bit-identical (verified by qpos equality).

**Alternatives**: OS threads per arm (non-deterministic, unsafe shared `MjData`);
separate processes (no shared world); alternating whole actions (turn-taking — rejected by
the operator).

## R3 · Preventing arm–arm conflicts

**Decision**: Three layers.
1. **Time-synchronized swept preflight.** Each motion segment registers
   `(arm, t_start, t_end, q_start, q_end, profile)`. A new segment is checked by sampling a
   shared timeline: at each sample time both arms' configurations (and held tools) are set
   on scratch data from their segment profiles (the other arm holds its end pose after its
   segment ends) and contacts are checked. Single-arm checks keep today's sampling exactly.
2. **Shared-zone lease.** The area around the pad is exclusive: the band where both
   reaches overlap (x ∈ [0.60, 0.84]) widened by a gripper hand's half-length (0.10 m) on
   each side, for |y| ≤ 0.40 m. A task must hold the lease for any waypoint inside it and
   releases it only after retreating out. Waiting tasks hold position. *Evidence*: with a
   lease on the bare band, arm 1 waited at x 0.547 (a handoff tool's hover) directly in
   arm 2's pad approach; every arm-2 path was rejected against its standing pose (seed 1,
   32/37). Pegs (y −0.53), socket rails (y ±0.44 / x ≥ 1.30), and the SAE rack (x ≥ 0.98)
   stay outside the widened area.
3. **Live contact guard** (unchanged) stops the run on any unintended contact.

**Rationale**: Outside the band the arms' regions are physically separated by design
(spawn zones and storage exclude the band), so the lease plus synchronized sweeps cover
the realistic conflict set without a full multi-robot motion planner.

**Alternatives**: global roadmap/trajectory optimisation (far beyond KISS); velocity
obstacles (unneeded given the lease); relying on the live guard only (fails after contact).

## R4 · Handoff pad placement

**Decision**: A pad body at x = 0.72 m with two staging spots at y = −0.12 and +0.12 m, top
at the rack height (0.012 m). (Planned at ±0.17 m; the smaller pad was needed for every
seed's scatter to sample with twelve handoff tools — see R5.) Wrenches, levels, and pry bars lie with their length along y
(yaw ±π/2) so long tools stay inside the band; sockets stand upright at the spot centre.
Staging verification: tool supported by the pad, within 20 mm of the spot centre, flat
(wrench-like) or upright (socket), at rest.

**Evidence** (IK sweep, arm 2 deployed, hover z = 0.24 and grasp z = 0.024, yaws 0/90/180/270,
seeds HOME and HOME aimed at the target): every candidate with x ∈ {0.68, 0.72, 0.76},
|y| ≤ 0.20 is reachable by **both** arms at hover and grasp on both grasp axes. Spot
distance from each base: 0.740 m.

**Alternatives**: pad along x (long tools would protrude into the arms' private regions);
one spot (serializes all handoffs); three spots at y = 0 as well (arm 2 loses the 0° yaw at
y ≥ 0 — still solvable at 180°, kept as an option if throughput needs it).

## R5 · Cross-reach scatter

**Decision**: Scene-002 spawn regions are per arm and exclude the band, wall standoffs
(y ≥ −0.42 m for x < 0.95 m), storage units, and the pad. Reach limits: 0.36–0.76 m from arm
1's base; 0.32–0.76 m from arm 2's base. The profile declares `handoff_count` (default 12):
per seed, exactly that many tools are chosen by the seeded RNG to spawn in the *other*
arm's region; the rest spawn in their storing arm's region.

**Rationale**: A fixed count makes SC-002 (≥ 8 handoffs) deterministic rather than
probabilistic, while the seeded choice keeps runs varied. Reach limits come from the sweep
(hard failures only at ≥ 0.80 m and at 0.33–0.37 m behind arm 1 without the aimed seed).

**Alternatives**: probabilistic share (could yield < 8 handoffs); spawning in the band
(both arms could reach — no forced handoff).

## R6 · Job planning

**Decision**: One worker per arm. Before each action the worker re-observes (committing only
its own arm's grasp state) and picks the highest-priority job:
1. **COLLECT** — a staged tool whose storing arm is this arm (needs the lease).
2. **DIRECT** — a tool this arm stores and can reach.
3. **STAGE** — a tool the other arm stores, that only this arm can reach, with a free spot
   (reserves the spot; needs the lease for the drop).
Ties break by size then id. Claims make a tool (and spot) exclusive to one arm until its
job finishes. An arm with no job waits (holding position) while the other arm may still
create work for it. A motion blocked by the other arm waits and replans for up to 10 s
(30 s for the shared-zone lease). When both arms are idle with tools unverified, the
bench settles 1 s and is re-checked (up to three rounds, since a stored tool can fail a
single verification sample while it sways); then the run fails honestly, naming the
tools left over. Arm 2 deploys at run start while arm 1 begins working
(deploy swing is preflighted against arm 1's current and in-flight motion). Deployable arms
stow when all tools verify.

**Alternatives**: central global scheduler (more coupling, same result); greedy nearest-tool
(non-deterministic ties, starves the pad).

## R7 · Grasp bookkeeping per arm

**Decision**: `observe(commit=…)` accepts an arm id: a worker commits only its own arm; the
display and report snapshots never commit.

**Rationale**: The seed-8 incident showed an observation at an arbitrary moment can clear a
held tool mid-transfer and make preflight treat it as an obstacle; with two arms, one arm's
action boundary is an arbitrary moment for the other.

## R8 · Storage and reach fixes

| Fix | Decision | Evidence / rationale |
|-----|----------|----------------------|
| SAE rack | 9 distinct slots in one column along y at x = 1.10 m, pitch 0.068 m; rack base and spawn exclusion widened | Old catalog placed 9 slots at 2 positions |
| Wall pegs | Peg centre y = −0.530 m, half-length 0.045 m (75 mm protrusion); seat point 12 mm beyond the peg centre; verification y tolerance ±0.040 along the peg | Fingertips reached the wall face with 45 mm pegs |
| Peg approach | Transfer via an IK-checked stand-off 0.20 m (else 0.14 m) out from the wall, then hover; from the hover on no transit fallback; align the ring's x/z 45 mm in front of the peg tip (≤ 4 tries, 1 mm), then slide on; lift before withdrawing | 0.25 m was out of reach near arm 1's base; a fallback tuck during a seat correction swung the loaded hand into hung `wrench_m9` (seed 7, run at 9/37); a ring meeting the tip off-centre levered `wrench_m8`/`m10` into the hand |
| Peg pick yaw | Wall-peg tools are gripped with the gripper x axis along the tool's +x, so the peg approach uses wrist rotation π/2 | IK sweep: rotation π/2 solved hover, pre-insert and seat at all 12 pegs; 3π/2 at only 6 (`wrench_m16` failed IK at its hover) |
| Long tools | Levels and pry bars lie flat in a 4-slot tray (x 0.03 m, y 0.40–0.604 m, pitch 0.068 m, 18 mm end gaps) within arm 1's reach, replacing wall pegs | Gripped off-centre, long tools pivoted and slid off pegs (operator decision: flat tray); tray slots solve IK at yaw 0 and π; a 300 mm level landed on a 3 mm-clear end stop |
| Grip torsion (scene 002) | Finger pad friction `1.8 0.06 0.003` (scene 001 keeps `1.8 0.025 0.003`) | Hung wrenches twisted about the finger contact normal; sliding 2.0 was tried and reverted because a released socket rode away on one finger; scene-001 physics stays bit-identical |
| Staging accuracy | Align the carried tool's xy over the spot (≤ 4 tries, 4 mm); sockets are set 3 mm into their rest height so the pad carries them, then settle 0.2 s, before the fingers open | Probe (seed 0, `socket_m10`): aligned to 0.3 mm and lowered to 2 mm above rest, the socket jumped 31 mm on release with one finger still in contact |
| Wall height | Wall panel top lowered from 0.55 m to 0.50 m; peg labels 50 mm above each peg | Arm 1 carrying a tool from behind its base to the pad struck the wall top at z 0.55 m |
| Spawn reach (clear profile) | Every clear-profile zone capped at 0.76 m from its arm's base | `socket_sae_three_eighths` spawned 0.80 m from arm 2's base, out of both arms' reach |
| Survey evidence (seed 7) | `scripts/survey_storage.py` | 28/37 before the tray and reach fixes; 33/37 after them (remaining: `level_300` end stop, `wrench_m8`/`m10` pivot, `wrench_m16` IK); **37/37** after the peg pick yaw, pre-insert alignment and tray end gaps (12 via the pad, 142 s wall) |
| Rail posts | Radial clearance 1.5 mm (post radius = bore − 1.5 mm); measure socket xy above the post and correct (≤ 4 tries, 1 mm) before lowering | 5.6 mm landing error vs 0.5 mm clearance |
| Settle before verify | Up to 1.5 s, checking every 0.05 s, before a storage verdict | Hang verified after +0.7 s |
| Steady peg verification | Hung wrenches verify only after the post-peg retreat and on 6 consecutive samples (0.3 s) within 3 s; other holders keep the single-sample check (scene 001 step sequence unchanged) | `wrench_m18` (seed 7) verified at the still end of a swing, then failed the planner's storage check at 0.116 rad/s (limit 0.10) with every pose term passing |
| Staging retreat clears the lease | After staging, the arm retreats to x = band edge ∓ (0.10 + 0.08) m (0.42 / 1.02), clearly outside the leased area | Seeds 0 and 7 reached 36/37 (11/12 handoffs) and failed identically: arm 1 retreated to x 0.50, the leased area's edge, kept the lease while idle, and arm 2 timed out after 30 s waiting to collect the last staged tool (seed 0: arm 1 idle 533.0–563.0 s). Simultaneity in these runs was 31–36 % with the widened lease |
| Carried tools may not strike tools | The contact guard (preflight and live) rejects any penetrating contact between a held tool and another tool | Seed 1 replay: a stored `wrench_m9` never settled after `wrench_m11` swung into it at 421.95 s while arm 1 carried `level_300`; tool-on-tool contacts were not checked, so the run ended at 36/37 with nothing reported |
| Peg rows clear each other | Lower peg row at z 0.20 m (was 0.26 m); the upper row stays at 0.42 m | With the new guard, seed 1 stopped on `wrench_m12 / wrench_m13`: hung in one column, every pair but m8/m9 overlapped (up to 33 mm for m18/m19). At 0.20 m each column clears by 27 mm or more, the lowest tip is 27 mm above the bench, arm 1 reaches every lower peg's hover, insert, seat, and stand-off poses, and the seed-7 isolation survey stores 37/37 (12 via the pad) |
| Reach tolerance under load | A move that ends > 8 mm from its target settles 0.3 s, then makes one IK-solved, preflighted correction (< 25 mm) before failing | Arm 2 carrying `wrench_m15` to the pad at full reach ended 8.5 mm off (seed 1) |
| IK seeds | Append HOME rotated to face the target; picks try yaw and yaw + π | Aimed seed solved all four near-base hover poses; yaw + π rescued every other sweep failure |
| Spawn zones | Reach 0.36/0.32–0.76 m; wall standoff; band excluded | Beyond-reach and wall-contact failures |

## R9 · Evidence for simultaneity and speed-up

**Decision**: Reports record each arm's motion segments; the runner computes
`simultaneity = |overlap of both arms' motion time| / |union of motion time|`. A `--serial`
execution mode runs the same planner with at most one arm moving at a time, giving the
SC-005 baseline on the same seed.

**Evidence (2026-09-13, first complete runs)**: `scripts/run_demo.py --headless --scene 002`
on the code with the widened lease, staging set-down, steady peg verification, loaded-reach
correction, and lease-releasing staging retreat.

| Seed | Status | Stored | Handoffs stored/staged | Simultaneity | Simulated | Wall |
|------|--------|--------|------------------------|--------------|-----------|------|
| 0 | complete | 37/37 | 12/12 | 38% | 539.9 s | 346 s |
| 7 | complete | 37/37 | 12/12 | 33% | 572.2 s | 373 s |

Serial baseline, seed 7: `complete`, 37/37, 790.1 s simulated vs 572.2 s simultaneous, a ratio of **72.4%** (SC target ≤ 70 %; missed by 2.4%).

Simultaneity is below the SC target of 40 %: the leased area around the pad serializes
most pad traffic. Raising it without reintroducing pad standoffs is deferred to feature 005
(shared intent and separation monitoring). Seeds 0 and 1 serial, and seed 1 simultaneous, pending.

## R10 · Compatibility and supersession

**Decision**: Scene 001 keeps `CleanupPlanner` and the blocking path (the arm-alternation
tweak added earlier for scene 002 is reverted there). Spec 002's statements mandating
serialized shared-zone motion and excluding handoffs (spec edge cases, FR on overlap
serialization, research R5) are superseded by spec 004; the constitution gets Amendment 2
for principle 7.
