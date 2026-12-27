# Loose bolts and nuts

[Four pairs in close-up](Loose4.mp4) · [All 16 pairs](Loose16.mp4) · [Measurements](results.json)

![Drawer and first joint](Joint.gif)

The upper Cartesian arm pushes a sliding drawer into position. Its jaws lift an individual
bolt by the head. The lower arm grips the corresponding nut from below, lifts it off
two rails and presents it under the fixture. The bolt passes through openings in two
fixed plates. The top wrist rotates while the lower jaw assembly raises and restrains the nut.
Both release and withdraw. Every completed pair is rechecked after the next cycle
and after a final one-second dwell.

## What was measured

In the 16-pair run, seed 0, the drawer travelled 61.019 mm. The largest measured
horizontal axis offset at nut presentation was 0.608 mm. All pairs stayed seated at
175.39 s. The report includes four shorter runs with four pairs each, seeds 0 through 3.
The first four starting offsets for seed 0 are reused in the long test.

The simulation steps every millisecond. Every 20 ms it samples both fingers on each
hand. A missing contact during transfer or insertion halts the job. Once the bolt is
in the plates and the nut has engaged, the test records missing bilateral contact
as `misses` and checks actual relative rotation and final seating. There were 29 such
hand samples out of 5,760 while turning in the long test. A contact audit on the recorded
poses found no hand contact with other parts outside the intentional drawer push and release.
The run-time guard was added after that replay check.

The first drawer design blocked the lower wrist and dropped the nut. The final drawer
opens toward the joint. The negative tests offset the nut by 4 mm and command zero
rotation. Both stop before the joint can be accepted.

## Boundaries

This bench isolates a difficult subtask of [roof assembly](../bay/). It uses two Cartesian
arms and a sorted two-level drawer. The forklift has yet to perform this operation.
All bolts and nuts are free bodies with gravity. Spring and damping forces on the arm
slides and wrist axes drive the hands. The visible rail housings illustrate those axes.
There are no grasp constraints, captive fasteners, or part pose updates during a run.

The fixture has 26 mm square through openings, round head bolts with 19 mm shanks,
and square nuts. Software checks the centres before activating a compliant thread
model with a 6 mm lead. This converts measured relative rotation to axial reaction.
The nut is also advanced by the lower hand. The model omits individual thread teeth,
cross-threading, cutting, specified tightening torque and structural preload. It assumes
known positions with small seeded disturbances. The fixed plates cannot separate.
These are simulation dimensions only.

## Run

From the repository root with the video extra installed, run
`uv run --extra video python scripts/run_loose.py --pairs 16 --record artifacts/loose.mp4`.
The default JSON report goes to `artifacts/loose.json`. The replay samples frames
at varying speeds. The displayed clock is simulation time.
