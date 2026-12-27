# Generalization experiment • shared Panda relay

How far can the same local joint weighting transfer when the station changes?
The relay is a separate MuJoCo benchmark in the workshop. It does not alter the two
cleanup scenes. It addresses simultaneous manipulation and repeated transfers.
The even spacing, common clock and known pad assignments make it a simpler planning
problem than a cluttered shop.

## Findings

[Watch three consecutive 12-arm rounds](Relay-12.mp4) on the perturbed seed-101
layout. The 19.6-second clip renders the sampled attention run with no pickup
remeasurement. No uniform fallback was enabled.

Both controllers had the same station-level pass/fail outcome on all 61 paired cases.
Each passed 53 and failed 8. These include deliberate failure probes, not a random
estimate of operational reliability. The 58 one-round cases cover 57 distinct layouts
(the 12-arm 0.86 m ring appears in two suites). Three more cases use multiple rounds.

| Test | Frozen attention | Uniform baseline |
|---|---|---|
| 12 arms, 10 held-out layouts | 10/10 stations | 10/10 stations |
| 100 arms, one perturbed layout | 100/100 blocks | 100/100 blocks |
| Worst horizontal error, 100 arms | 2.78 mm | 2.35 mm |
| Simulated time, 100 arms | 18.20 s | 18.08 s |
| Fixed 3.32 m circle | 38 passed, 39 and 40 collided at home | Same |
| 12 arms, variable pitch | 0.40 m collided, 0.44–1.43 m sampled passes, 1.44 m failed IK | Same |
| 12 arms, fixed pickups | 7 complete rounds, then 0/12 within spec | 7 complete rounds, then 8/12 within spec |
| Remeasured pickups | 12 rounds, 144/144 transfers | 12 rounds, 144/144 transfers |

The largest tested station spanned 27.38 by 27.39 m between base extrema.
The corresponding bench was about 28.03 m square. Finishing one such trial does
not identify a maximum number of arms. The crowding boundary is specific to the
inward-facing layout and HOME posture. On the other end, the 1.56 m case trips
the local workspace check before IK. The span sweep also failed at 0.34 and
0.37 m because the starting poses already overlapped.

On the repeated seed-101 transfer, maximum horizontal errors reached 14.55 mm
and 13.20 mm respectively in round eight. With ideal block-center observations
between rounds they stayed below 2.30 and 2.05 mm respectively over a full circuit.
This ablation changed pickup coordinates, with the same weights and same release
goals. It does not measure tolerance to sensing error. Pass/fail agreement is
descriptive and does not establish statistical equivalence. Similar behavior is
plausible because both controllers share the mechanics, constraints and schedule.

## Run

From the project root with the existing pinned environment, try the following.

~~~sh
uv run python scripts/relay.py --arms 12 --shape jitter --seed 101 --rounds 3 --trace run.npz
uv run --extra video python scripts/render_relay.py run.npz relay.mp4
uv run python scripts/relay.py --suite transfer
uv run python scripts/relay.py --suite scale
uv run python scripts/relay.py --suite large
uv run python scripts/relay.py --suite crowd
uv run python scripts/relay.py --suite span
uv run python scripts/relay.py --suite edge
uv run python scripts/relay.py --suite stress
uv run python scripts/relay.py --shape jitter --seed 101 --rounds 12
uv run python scripts/relay.py --shape jitter --seed 101 --rounds 12 --feedback
~~~

Each layout produces one JSON line per controller. Inspect the success and failure fields.
A completed sweep can include failed tasks. Single-layout traces store the attention run
at 25 samples per simulated second. The renderer uses every third sample for 3× playback.
The saved coordinates drive only the offline renderer. On headless Linux use MUJOCO_GL=egl
with a working EGL installation. Physics alone needs no display.

## What is shared and what was learned

Every arm uses the workshop's Panda joint limits, geometry, gravity compensation, actuator
gains, contact pads and six-component pose error. The simulator shares mesh definitions
and omits visual-only meshes during benchmarks. The rigid bodies, free blocks, contacts,
gravity and collisions coexist in one model. No object is attached to an arm. Each arm has
a local copy of the same control law, with two fixed logit coefficients fitted on planar
data. Planning uses the existing scene-002 arm-1 solver in local coordinates. The control
condition uses the workshop's original uniform damped least squares. No baseline retry
is allowed for attention. Both conditions use identical movement bounds and success tests.

The programmed scheduler moves every arm through the same phases. The hand lifts a 50 mm,
80 g cube, carries it via HOME to the next pad, releases it and withdraws. The solver
computes each irregular route separately. On the regular ring each arm sees the same local
poses, so one route is rotated by the base transforms. That case tests physical scaling
and interaction, not N independent predictions. All routes are planned from known layouts.
No multi-agent learning, vision, asynchronous scheduling or hardware is claimed.

## Geometry and failure criteria

For N equally spaced bases with chord spacing p, the base circle diameter is
D = p / sin(π/N). The square support table extends 0.32 m past the largest absolute
base coordinate on each side. Pads lie d = 0.355 m inward from adjacent chord
midpoints. Each required horizontal reach is √((p/2)² + d²), independent of N.
Growing a ring at fixed spacing therefore leaves the nominal reach unchanged.

An independent upper bound for a perfectly vertical gripper follows from the pinned
link offsets in meters. The shoulder-to-elbow and elbow-to-wrist lengths sum to
L = hypot(0.316, 0.0825) + hypot(0.384, 0.0825). The wrist-to-flange offset contributes
at most 0.088 m horizontally. The wrist height for a tip at z is z + 0.107 + 0.1029.
With shoulder height 0.333, the horizontal reach is bounded by
r = 0.088 + √(L² − (z + 0.2099 − 0.333)²). At z = 0.026 this gives
p ≤ 2√(r² − d²) ≈ 1.43556 m. This is necessary for exact vertical geometry, not a
guarantee of a legal path. The solver has finite tolerances and a bounded workspace.

Jittered layouts displace each base by up to 45 mm per axis. Ovals stretch the base
circle by factors 1.13 and 0.87. Both perturb yaw by up to 0.12 rad, each pad coordinate
by up to 35 mm and pad yaw by up to 0.16 rad. The reported spans are base-coordinate
extents, not the side length of the table.

The control clock is 10 ms with five physics steps per tick. Scratch path samples are
spaced at most 0.025 rad apart. The live contact guard checks at each control tick.
A failed IK solve, unintended sampled contact, lost two-finger contact during transport,
insufficient lift or failed final verification stops the station. Success requires
every block above 170 mm at lift, then released, supported by the bench, upright
(Rzz > 0.98), within 13 mm horizontally and 4 mm vertically of the target, below
15 mm/s and 0.1 rad/s following one second of settling. Cube yaw is unconstrained.
These are sampled checks. They do not certify continuous collision avoidance.

The initial 0.75 s minimum segment time lost bilateral contact in seed 7 pilot tests.
The 1.45 s minimum was chosen on that pilot and held fixed across both methods.
To reproduce the pilot use --min-time 0.75 --shape jitter --seed 7 or substitute oval.
The held-out transfer suite uses seeds 101, 202, 303, 404 and 505. Boundary searches
are exploratory. Repeated transfers keep the actual post-release poses. By default
the next pickup aims at the nominal pad. With --feedback the scheduler remeasures
the planar block centers between rounds. Goals and solver coefficients remain fixed.

## Recorded cases

The [paired run ledger](relay-results.jsonl) retains failures. Each line records one
controller on one case. The suite label identifies the command above. For the extra
cases, run the following commands.

~~~sh
uv run python scripts/relay.py --arms 100 --shape jitter --seed 1201
uv run python scripts/relay.py --arms 37 --pitch 0.2815556692586905 --seed 0
~~~

The 100-arm image is a second run of the seed-1201 lift. It shows all 100 blocks
above 170 mm at 6.35 simulated seconds. The blue-green squares are the vacated pads.
The first run supplied the end-to-end results.

![100 Panda arms after simultaneous pickup](Relay-100.png)
