# ADR 007 · One learned network for every arm

Accepted 2026-12-27 as an opt-in controller (`--controller neural`). The analytic solver stays the
default because it still completes scene 002 more reliably. All results are local simulation runs.

## Decision

One 18,953-parameter network drives both arms. It takes the current joints and a goal pose and
proposes joint changes, repeatedly, until the pose is reached. It replaces inverse kinematics
only: motion timing, swept-path checks, contact guards, and verification are the existing code.

The network is a small transformer with one token per joint. Joints exchange *screws*: the
rigid-body motion each joint causes at the gripper. Scores, messages, and outputs are inner
products of those screws, so its decisions do not change with where or how the robot is mounted.
This follows the idea of Screw Attention (Magassouba, [arXiv 2610.00904](https://arxiv.org/abs/2610.00904));
it is an independent design for this task, not a reproduction of that paper's policy or results.

## One network per arm, or one for all?

One. Share of 400 held-out goals reached from a single random start within 100 steps, to 0.4 mm
and 3 mrad. One training seed per row, so differences of a few points mean little.

| Network (parameters) | Trained on | Arm 1 | Arm 2 | UR5e | iiwa 14 | Gen3 | UR10e | xArm7 |
|---|---|---|---|---|---|---|---|---|
| Analytic solver | – | 64 % | 64 % | 56 % | 58 % | 59 % | 53 % | 53 % |
| Screw (19 k) | arm 1 only | 75 % | 72 % | 28 % | 62 % | 64 % | 34 % | 43 % |
| Screw (19 k) | arm 2 only | 75 % | 72 % | 22 % | 63 % | 62 % | 25 % | 38 % |
| Screw (19 k) | both | 74 % | 72 % | 28 % | 62 % | 61 % | 34 % | 42 % |
| Screw (19 k) | generated arms, no Panda | 70 % | 66 % | 34 % | 59 % | 60 % | 37 % | 52 % |
| Same inputs as numbers (21 k) | both | 70 % | 68 % | 0 % | 24 % | 5 % | 0 % | 1 % |
| Same inputs as numbers (21 k) | generated arms, no Panda | 49 % | 48 % | 14 % | 34 % | 38 % | 20 % | 16 % |
| Flat network (583 k) | both | 77 % | 76 % | 0 % | 21 % | 1 % | 0 % | 4 % |
| Flat network (583 k) | generated arms, no Panda | 0 % | 0 % | 0 % | 0 % | 0 % | 0 % | 0 % |

- A network per arm gains nothing here. Both workshop arms are the same Panda, and a network
  trained on one drives the other equally well.
- On the arms it was trained on, structure is not needed: a flat network 30 times larger is as
  good or slightly better. Structure pays on arms never seen, where the flat and plain-input
  networks mostly fail.
- On the UR arms the network is still well below the analytic solver.
- UR5e results led to one change in the generated arms (multi-turn joints), so UR5e is not a clean
  test arm. UR10e and xArm7 were added afterwards.

The analytic figure is one start with no restarts, for a like-for-like comparison. The adapter
gives both controllers several starts; with those, the network found joints for all but 13 of the
3,008 poses it was asked for in the four scene 002 runs below.

## In physics

| Scene | Seeds | Network | Analytic solver |
|---|---|---|---|
| 001, six wrenches | 0 1 2 7 19 42 73 101 2026 9999 | 10/10 complete | 10/10 complete |
| 002, 37 tools, two arms | 0, 1, 2, 7 | 21, 33, 37, 36 stored (1/4 complete) | 37 on all (4/4 complete) |

Scene 002 failures, each ending or blocking an honest, reported run:

- Seed 0: a deadlock recovery interrupted arm 1 twice between closing its fingers and the verified
  lift. The recovery does not remember that grasp, so the wrench was dropped at the home pose,
  twice in the same place; a later pick touched the pile. This gap is in the recovery code, not in
  either controller, and is not fixed here.
- Seed 1: a finger pressed 0.58 mm into the SAE rack while releasing (the guard allows 0.5 mm).
- Seed 7: one SAE wrench set aside after three blocked attempts beside a neighbouring wrench.

## What physics taught that kinematics did not

1. From one start, about 1 % of descents reached the goal by swinging a joint a radian or more,
   which spoiled a grasp. Penalising travel in training did not remove it. Proposing from several
   starts and using the smallest move did.
2. The network knows nothing of the arm's volume, and folded link 5 into link 1 at the peg
   nearest arm 1's base. MuJoCo now rejects self-colliding proposals.
3. Accepting the first answer inside tolerance left a median 0.18 mm error against the analytic
   solver's 0.03 mm. Refining each proposal brought it below 0.01 mm.

## Reproduce

```powershell
uv run --extra train python scripts/train_arm_policy.py --kind screw --arms both --updates 3000 --output artifacts/base.npz
uv run --extra train python scripts/train_arm_policy.py --kind screw --arms both --updates 1500 --travel 0.02 --lr 1e-3 --start artifacts/base.npz --output artifacts/arm_policy.npz
uv run python scripts/evaluate_arm_policy.py artifacts/arm_policy.npz
uv run python scripts/verify.py --controller neural
```

About 20 minutes on one CPU core. Per-network scores and per-seed outcomes are in
`specs/007-learned-arm-control/results.json`. A solve takes about 60 ms against 1 ms for the
analytic solver, which slows headless scene 002 runs but not simulated time.
