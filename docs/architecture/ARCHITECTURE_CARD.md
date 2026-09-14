# Capability card · Wrench cleanup

**Intent:** return the six known misplaced wrenches to their assigned rack slots.

**Authority:** workspace observation, misplaced-tool observation, pick, place, location
verification. The deterministic baseline runs today; external model proposals use the
strict JSON boundary when a provider is added.

**Untrusted boundary:** exact actions/arguments and finite observation timestamps. Reject
unknown fields, stale motion proposals, nonexistent tools, wrong slots, occupied-gripper
picks, moving/out-of-workspace tools, and placements of unheld tools.

**Motion guards:** downward IK with joint limits; quintic commands bounded to 1.2 rad/s
and 6 rad/s²; collision samples at most 0.025 rad apart; live contact checks every 0.01 s.
Only intended tool/finger contacts and the modeled hardmount are accepted.

**Grasp evidence:** bilateral contact and lift above 0.17 m, with contact persisting
through lift and transfer. Simulated friction carries the tool; no weld or attachment.

**Storage:** released tool within 13 mm of assigned xy, 4 mm of assigned z, 0.12 rad
of target yaw; upright Rzz>0.98; speed below 0.015 m/s and 0.1 rad/s; supporting rack
contact. All six remain valid after an additional second of settling.

**Commit point:** append a successful receipt after its physical outcome passes. A
completed run additionally requires the final complete-world verifier.

**Failure:** halt, hold current arm targets, and record seed, observed world, completed
actions, and error. Reset/replay is explicit. Never replace physical failure with success.

**Limits:** trusted Python can access adapter internals; JSON validation is not an OS
sandbox. Sampled collision checks are a local guard, not complete planning or hardware
safety certification. Spawn layouts deliberately reserve clearance and exclude inner reach.
