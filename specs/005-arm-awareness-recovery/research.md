# Research: Dynamic arm awareness, collision prediction, and recovery

Evidence log for feature 005, measured locally (MuJoCo 3.13.0, scene 002, clear scatter profile).
Each entry: what was observed, the decision, and the evidence behind it. Runs are seeded; reports are
in `artifacts/` under the names given.

## R1 · Awareness cost and the optimizations that kept behaviour identical

**Observed**: With the awareness layer (intent, clearance measurement, contact classification) a full
seed took far longer than the ~350 s wall time of feature 004; five parallel runs each used a full core
yet recorded only a fraction of a demo in ten minutes.

**Profile** (10 simulated seconds, seed 0): awareness cost 3.47× the wall time of the same run without it.
The largest costs were a Python loop over every contact on every physics step (including tools resting on
the bench), a full forward pass for every clearance forecast, and index arrays rebuilt from Python lists on
every clearance sample.

**Decision**: filter penetrating contacts in bulk; forecast with kinematics only (clearance reads geometry
poses only); cache pair index arrays, bounding radii, and body names per grasp/phase state.

**Evidence**: overhead 3.47× → **1.40×** (0.89 wall seconds per simulated second). Joint positions, joint
velocities, incidents, and yield episodes were **bit-identical** to the unoptimized code on the same 10 s.

## R2 · Deadlocks that were "recovered" but never resolved

**Observed** (seed 0 and seed 7, viewer and headless): both arms froze beside each other. Seed 0 logged six
deadlocks between `link6` and `a2_link5` about 6.8 s apart; seed 7 logged six between `link5` and `a2_hand`
about 6 s apart; each run ended at the per-run recovery bound. The replay showed the yielding arm parked
52 mm from the other (stop distance 50 mm) while the arm with priority crept at 1–2 % speed.

**Causes and decisions**:

1. *Creeping never counted as blocked.* Only an exact speed of zero reached the deadlock check, and a change
   of closest body pair restarted its clock. **Decision**: a stall watchdog escalates any arm below 5 % of
   planned speed for the deadlock window — a recoverable deadlock when blocked by the other arm, a retryable
   blocker when blocked by the environment.
2. *Withdrawal did not move a stationary arm.* Recovery reverses the yielder's recent path, but a yielding arm
   records no motion, so the reversed path was its own pose (moved < 1 mm). **Decision**: after withdrawal, the
   yielder must open at least half the caution band from the other arm, using the checked home-then-tuck
   transit if needed; otherwise the attempt fails.
3. *Both arms were handed the same jobs again.* **Decision**: after a deadlock or arm–arm contact, the withdrawn
   arm gets no new job until the other arm's job finishes (or the other arm is idle, or 30 s pass).
4. *An idle arm parked in the way was never moved.* In seed 7 arm 2's job was cut short by a recovery, leaving
   its gripper on the handoff pad with no work; arm 1 was withdrawn five times against it. **Decision**: an idle
   arm low over the bench or inside the shared pad area moves home (once per pose), and recovery withdraws an
   idle arm before a working one.

**Evidence**: after decisions 1–3, seed 0 passed its deadlocks after two recoveries and continued to 257 s;
seed 7 recovered five deadlocks (right of way granted in both directions) and reached 30/37. Decision 4 is
covered by `tests/integration/test_idle_clear.py`; its seed runs are pending.

## R3 · Ordinary failures as blockers instead of run failures

**Observed**: a socket released 26 mm off its pad spot (2 mm past tolerance) ended seed 0 at 17/37 although it
could simply be picked up again.

**Decision** (operator, 2026-09-14: "we don't have to kill the whole simulation on a fail"): a failed job is a
blocker — only that arm withdraws and returns home along checked paths, a `task_failure` incident is recorded,
the world is re-observed, and the work is retried while the other arm continues; 3 attempts per tool, then the
tool is set aside; more than 12 blockers end the run (spec FR-020, constitution Amendment 3).

**Follow-ups found by the sweep runs**:

- A held tool whose placement kept failing was retried until the blocker bound ended the run (seed 0: ten
  identical stalls of `socket_m10` against a fallen `socket_m8`; seed 7: eleven identical IK failures for a
  reversed `wrench_m12`). **Decision**: a held tool that has been set aside is put down on a clear bench spot.
- The per-run recovery bound ended productive runs (seed 7: six recoveries, each followed by progress, ended
  at 30/37). **Decision**: the bound counts recoveries without cleanup progress.

**Evidence**: seed 0 with blockers, set-aside, and the progress bound reached **35/37** with 10/11 handoffs,
ending honestly with `socket_m8` and `socket_m10` named as set aside.

## R4 · A blocked pick finds another way

**Observed** (operator screenshot): several wrenches beside the handoff pad were never picked; every retry
repeated the same grip, whose open fingers closed into the obstacle.

**Decision**: a pick ranks alternative grips (slide along the handle ±4 cm, turn the wrist ±30°, sockets at
0°/45°/90°), pre-checks each on scratch data for reach and for finger clearance from anything but the tool and
the bench, tries every unflipped grip before any flipped one, and remembers grips that physically failed at the
tool's current pose. A reversed grip on a wall-peg tool is regrasped before the peg approach; regrasp and
set-aside spots avoid every declared keep-out area. A nudge for tools with no clear grip is specified
(FR-027) but not yet implemented.

**Evidence**: `tests/integration/test_grasp_candidates.py` — a socket placed where the default finger lands
blocks the default grip, the wrench is still picked with an alternative, and a remembered grip is skipped.
The seed-1 wrench behind arm 1's base that previously needed a regrasp is now picked the right way round
directly (`tests/integration/test_regrasp.py`). An early ordering that tried a flipped default grip before
unflipped alternatives reversed `wrench_m12` in seed 7 and dropped that run to 17/37; the unflipped-first order
fixed it.

## R5 · Sockets stuck to a finger on release

**Observed** (seed 0): `socket_m8` missed its pad spot by 25–31 mm, later fell over beside `rail_m8`, and once
rested 7 mm high on its post. A probe of the real path showed arm 2 setting the socket down exactly on its spot;
as the gripper opened, the socket slid 28 mm along the closing axis with one finger still touching it, then rose
with the hand and was carried away.

**Cause**: sockets were gripped 6–7 mm above their centre (the same grip height as flat tools). A contact log at
release showed the right fingertip resting on the socket's top rim (contacts at the rim height, z 0.040), so the
opening finger dragged the socket by friction. A simplified staging probe that skipped the slow final approach
did not reproduce it.

**Decision**: in scene 002 sockets are gripped at their centre; flat tools keep the 7 mm offset, and scene 001
has no sockets.

**Evidence**: with the centred grip the same staging leaves `socket_m8` 0.4 mm from its spot, upright, with no
finger contact; handoff-pad, grasp-candidate, storage-reliability (rail seating), and scene-001 baseline tests
pass (10/10).

## R6 · Fingertips near supports, and set-downs off the bench

**Observed** (seed 0 after the centred socket grip): nine blockers were fingertips against the handoff pad or
the bench while staging, setting aside, or gripping sockets; the run ended at 30/37 on the blocker bound. A
socket set aside by arm 2 at x 1.89 fell off the bench.

**Measured**: finger collision geometry reaches 10.7 mm beyond the grip point along the approach. A socket
gripped at its centre therefore leaves about 3 mm between fingertips and its support — enough, unless the
socket is also pressed 3 mm into the pad (a leftover of the finger-riding workaround). Separately, awareness
slowed an arm whenever a finger came within 12 mm of the bench (stop at 2 mm), so a legitimate low set-down
crawled until the stall watchdog turned it into a blocker.

**Decisions**:

1. Sockets are set down just touching (no press) now that they are gripped at their centre.
2. While an arm grips, places, hands off, parks, regrasps, sets aside, or verifies, clearance between its
   fingers and support surfaces (bench, pad, rails, racks, tray) is not a reason to slow; actual penetrating
   contact is still an incident, and every path is still preflighted.
3. Regrasp and set-aside spots must lie inside one of that arm's spawn zones, all of which are on the bench.

**Evidence**: unit, stall, right-of-way, idle-clear, handoff-pad, grasp-candidate, storage-reliability,
regrasp, concurrency, and scene-001 baseline tests pass (81/81). Seed runs pending.

**Seed runs**: seed 7 **completed 37/37** (10/10 handoffs, simultaneity 36 %) with seven incidents, all
recovered — four deadlocks and three blockers (two collision-rejected paths beside a handoff, one pry bar
against the wall). Seed 0 reached 32/37 with only two incidents (`artifacts/run-002-0-support.json`); see R7.

## R7 · A withdrawal that is itself blocked

**Observed** (seed 0, 441 s): a deadlock while arm 1 handed off `wrench_sae_half` and arm 2 carried
`wrench_sae_seven_sixteenths`. Recovery chose arm 2 to withdraw both times; both withdrawals were rejected by the
preflight (`a2_link6` against arm 1's hand), and the run ended at 32/37 after two attempts.

**Decision**: recovery ranks the arms (idle first, then lower priority) and each further attempt on the same
incident withdraws the next arm in that ranking, so a blocked withdrawal is followed by withdrawing the other arm.

**Evidence**: stall, right-of-way, idle-clear, concurrency, unit, and scene-001 baseline tests pass (71/71). The
20-seed sweep on this code is in `artifacts/awareness-sweep.json`.

## R8 · Open
- The nudge primitive (FR-027) needs a contact rule that never lets fingertips touch the bench, since
  robot–bench contact is non-recoverable.
- The 20-seed sweep has not yet been completed on the current code.
