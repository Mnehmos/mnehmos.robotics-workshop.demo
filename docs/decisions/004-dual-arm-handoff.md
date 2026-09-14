# ADR 004 · Simultaneous dual-arm cleanup with handoffs

Accepted 2026-09-13 for scene 002. Scene 001 keeps its single-arm blocking path and stays
bit-identical (seed-8 qpos/qvel/ctrl fixture; `wrench_bench.xml` hash `6537f409…`).
Evidence and alternatives live in `specs/004-dual-arm-handoff/research.md`.

Both arms move in the same physics steps. Every motion and action is a generator that sets
only its own arm's actuators and yields once per step; one loop advances each arm's task,
then steps MuJoCo once. There are no threads and `MjData` has one owner. The blocking API is
the same loop with one task. `--serial` runs the same planner with at most one arm mid-task,
the baseline for the speed-up claim.

Arm–arm safety has three layers. A new segment is preflighted on a shared timeline against
the other arm's in-flight segment (both arms and held tools posed on scratch data). The area
around the pad (the overlap band x ∈ (0.60, 0.84) m widened by 0.10 m each side, |y| ≤ 0.40 m)
is leased to one arm at a time, so a waiting arm never stands in the other's pad approach. The live
contact guard still stops the run on any unintended contact. A blocked arm waits and
replans (≤ 10 s for a conflict, ≤ 30 s for the lease).

Handoffs use a pad in that band with two spots, (0.72, ±0.12) m. Twelve tools per seed spawn
only where the non-storing arm reaches. One worker per arm re-observes, committing only its
own grasp bookkeeping, then chooses collect > direct > stage with exclusive tool claims and
spot reservations. Staging verifies support by the pad, ≤ 20 mm from the spot, and rest. A
staged tool is never counted as stored. Displays and reports never commit an observation.

Storage changed where physics showed it could not work: nine distinct SAE slots; 75 mm wall
pegs with an IK-checked stand-off, ring alignment in front of the peg tip and a retreat
before the wrist turns; 1.5 mm rail clearance with measured alignment; levels and pry bars
flat in a tray within arm 1's reach instead of on pegs; firmer torsional pad friction
(`1.8 0.06 0.003`, scene 002 only); spawn reach capped at 0.76 m and kept 0.14 m off the
peg tips. A transit fallback (home, then tuck) is allowed only away from storage.

This supersedes spec 002's serialized shared-zone motion and its exclusion of handoffs
(constitution Amendment 2). It is not a general multi-robot planner: safety relies on the
spawn regions and storage keeping the arms apart outside the leased band.
