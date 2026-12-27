# Shared workshop • tool kitting

[Watch the physics replay](Kitting.mp4) · [Raw event logs](kitting-results.jsonl) · [Trained output weights](dispatch.json)

## Task

Each work order calls for a metric combination wrench and a 230 mm torpedo level
in separate fitted tray slots. Tool sizes, starting angles, locations, left/right
order and release times vary by seed. Parts are staged on the table from reset.
Orders become eligible from 0.40 to 13.49 seconds, or together at 1 second in the
batch stress test. Each arm can serve just the bays on its left and right.
The shared simulation arbitrates exclusive bay access every 100 ms with rotating
priority. Arms start, execute and finish independently at three joint speed caps
of 0.85, 1.0 and 1.2 rad/s. All have the same Panda hardware.

Each tool must touch both fingers at closure and at carry checkpoints, lift above
170 mm, cross a 68 mm divider, release and remain on the designated support after
withdrawal. A final check follows one extra second of physics. Limits are 13 mm
horizontal center error, 4 mm height error, 0.12 rad heading error, upright cosine
above 0.98, linear speed below 15 mm/s and angular speed below 0.1 rad/s. One
missing tool invalidates the kit. There are no live object pose writes or grasp welds.

The first seed-7 prototype stopped at about 22.4 s when a level clipped divider 9.
The infeed center moved from 154 to 185 mm from the divider for both controllers.
The video shows the revised development case. Joint-space preflight samples paths
in scratch data with the other arms at their current poses. A rejected arm/job pair
stays excluded. A neighbor can attempt that job. Unexpected live contact or loss of
grip stops the trial. The live guard samples every 10 ms, with five 2 ms physics
steps per sample. Brief contacts between checks can go undetected.

## What learned

The attention run uses the workshop's frozen two-coefficient joint weighting,
originally fitted to planar demonstrations. The baseline uses uniform damped least
squares. Both use exact simulator poses, the same route construction and the same
oldest-first local queue. Uniform fallback is off. These are hybrid controllers.

A separate duration network uses eight inputs from speed, tool type and the two
relative positions. It has 24 fixed random tanh units and a ridge-fitted readout.
Training used just the 48 completed attention moves on the 12-arm seed-7 fixture
and seed-83 jitter runs. The additional learned runs rank eligible jobs by longest
predicted duration first. That priority rule, access to bays, collision vetoes and
motion execution remain programmed. Only the duration estimate is learned for
dispatch. The model sees no arm count, station size or robot ID.

## Results

The two motion controllers agreed on kit counts in all ten initial paired cases.
Both completed nine entire stations. Of 152 kits per controller across the ten
cases, 151 passed. These are deliberately selected probes including a development
case and a structural failure. They do not estimate a population success rate.

Times are simulated seconds including settling. A dash means untested. The first
two columns use oldest-first scheduling. The third adds the trained local ranking
to the same attention solver. All three use the same bay locks and preflight.

| Workload | Uniform | Attention | Attention + ranking | Kits |
|---|---:|---:|---:|---:|
| 12 ring, fixture and arm 3 retires, seed 7 | 63.80 | 65.34 | — | 12/12 |
| 12 jitter, seed 83 | 51.21 | 53.62 | — | 12/12 |
| 16 oval, seed 39 | 52.69 | 44.03 | — | 16/16 |
| 12 ring, arms 3 and 7 absent, seed 7 | 65.91 | 68.64 | — | 12/12 |
| 12 ring, arms 3 and 4 absent, seed 7 | stalled | stalled | stalled | 11/12 |
| 24 jitter, seed 121 | 42.35 | 44.25 | 44.25 | 24/24 |
| 14 jitter, arm 6 retires, seed 214 | 49.06 | 50.87 | 50.87 | 14/14 |
| 14 jitter, arm 6 retires, seed 931 | 62.20 | 63.34 | 53.92 | 14/14 |
| 12 jitter, batch, seed 5001 | 48.67 | 49.45 | 35.53 | 12/12 |
| 24 jitter, batch, seed 811 | 58.83 | 60.22 | 37.12 | 24/24 |

The largest station spans 5.99 × 5.98 m between base extrema. All 24 robots
were active simultaneously. Their reach stayed local as the station grew. This
does not identify the maximum fleet size. Removing both eligible neighbors of bay
3 leaves its wrench and level untouched. Two separated outages leave every bay
covered. This limit follows from the eligibility rule. The experiment does not
show whether a more distant arm could reach the bay under a different rule.

In the replay, arm 0 rejects its approach to the level at 1.20 s and arm 1 starts
that job on the same tick. Arm 3 goes offline after returning home at 19.56 s.
Arm 4 finishes both jobs at bay 4 and then both at bay 3. Retirement tests loss
of future capacity. No robot fails while holding a tool.

The staggered 24-arm run offered no multi-job choice. It tests motion and local access
under load. The ranking changed two of three first choices on the adjacent
outage and the same kit remained unreachable. It changed zero of two first choices on seed 214, two of five on 931
and seven of twelve on the 12-arm batch. In that batch, the oldest-first tie break by
job ID sent arms 5 and 8 toward two routes rejected by preflight. Ranking avoided
both and kept every arm at two jobs. Different tie breaks or simple alternatives
could also do well. A few runs cannot establish that learning is necessary or
generally faster. Decision records list tick, arm, oldest-first choice and ranked
choice before any veto. Duration errors in the audit are mean absolute seconds
per completed move.

A follow-up batch released all 48 jobs at once on a fresh 24-arm layout.
The ranking changed 12 of 24 first choices. Every robot completed two moves.
Oldest-first reached 23 simultaneous jobs and gave two arms three tasks each.
With the same attention solver, elapsed time fell 38.4% on this case. Only one
batch was tested at this scale. An index-based tie break is a weak comparator
when all jobs arrive together.

Elapsed times use physics time. The initial display calculation counted one
extra 10 ms tick at termination. The published logs correct that offset.


## Does a simpler queue explain the speedup?

After seeing the two batch results, I added a stronger programmed comparison.
Arm i first looks for work in bay i. If neither job is available, it can still
help the adjacent bay. Within a bay, ties follow the original release order and
job index. Neither controller receives a new route, a larger workspace or a
different speed limit. The two batch seeds and the retirement case are reused.
Seed 989 was added after defining this comparison. Its nominal pitch is 0.99 m.

| Case | Uniform, own bay first | Attention, own bay first | Attention, trained ranking |
|---|---:|---:|---:|
| 12 batch, 5001 | 44.24 | 45.31 | 35.53 |
| 24 batch, 811 | 36.21 | 37.12 | 37.12 |
| 14 retirement, 931 | 54.34 | 56.15 | 53.92 |
| 12 wide batch, 989 | 47.88 | 48.03 | 54.75 |

Every row completed every kit. The 24-arm speedup over oldest-first disappears
with the own-bay comparison at fixed motion control. A simple tie break sufficed.
On the wider station, oldest-first took 45.24 s with uniform IK and 45.33 s with
attention. The trained ranking took 54.75 s. It encountered three infeasible
approaches and finished with four arms doing three jobs each. Oldest-first
encountered two such rejections and had two arms do three jobs each.
The seed and geometry both changed, so the experiment does not isolate pitch
as the cause. These cases support transfer of completion, with no reliable
speed advantage across layouts. All 37 records, including the missing kits,
are retained.

For the programmed comparisons, repeat the commands for seeds 931, 5001 and
811 with `--prefer-own`, once with each motion controller. For the wider case
run `python scripts/kitting.py --shape jitter --batch --arms 12 --seed 989 --pitch .99`
with both controllers and both programmed queues, then with `--learned`.
The audit reconstructs the available local jobs and the first attempted candidate
from recorded event sequences wherever decision fields exist.

## Reproduction

Run from the checkout after installing the video and dev extras. Repeat each
physics command with `--controller baseline` for the programmed comparison.
For the adjacent outage, 24-arm case and final four cases, also rerun the default attention controller with
`--learned`. The replay is a 3× rendering of recorded states from the first run.

```sh
python scripts/kitting.py --fixture --retire 3 --trace kits.npz
python scripts/render_kitting.py kits.npz kits.mp4
python scripts/kitting.py --shape jitter --seed 83
python scripts/kitting.py --arms 16 --shape oval --seed 39
python scripts/kitting.py --offline 3 7
python scripts/kitting.py --offline 3 4
python scripts/kitting.py --arms 24 --shape jitter --seed 121
python scripts/train_dispatch.py docs/kitting-results.jsonl
python scripts/kitting.py --arms 14 --shape jitter --seed 214 --retire 6
python scripts/kitting.py --arms 14 --shape jitter --seed 931 --retire 6
python scripts/kitting.py --shape jitter --seed 5001 --batch
python scripts/kitting.py --arms 24 --shape jitter --seed 811 --batch
python scripts/audit_kitting.py
```

Times in orders and events use 10 ms ticks. Arm, job and bay indices start at
zero. Logs before the dispatch extension omit the optional learned, batch and
decision fields. An event containing a collision describes a scratch rejection.
An actual stop during motion is recorded in the error field. Success requires
every kit even when no motion error occurred. The audit checks pairing, locality,
exclusive access and reported outcomes. Re-run the physics for independent
verification of contact and settling.
