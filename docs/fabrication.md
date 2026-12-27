# FAB 01 • steel skid

[Replay](Fab-01.mp4) · [Attention log](fab-attention.json) · [Uniform log](fab-baseline.json)

![Assembly sequence](Fab-01.gif)

The product is a small rectangular skid with a removable front tie and welded
rear crossmember. Two fixed 310 mm side rails are already in the jig, 200 mm
apart on center. Each crossmember spans 280 mm. Dimensions describe a
simulation fixture. The hollow sections use simplified solid collision shapes
with reduced effective density. The two holes in each mating face use square
clearances around cylindrical shanks.

| Arm | Attachment | Operation and acceptance |
|---|---|---|
| North | Teal cutting head | Traverse two 46 mm paths across stock, then verify both end drops fall clear |
| West | Parallel gripper | Lift each member under friction, place it across both rails and release within 3 mm of target |
| South | Copper welding lance | Trace four 44 mm paths at the rear joints, two on each edge |
| East | Gold driver | Align with two preloaded captive bolts, follow their descent and seat each within 0.5 mm of 16 mm travel and 0.02 revolutions of four turns |

All four fixed bases share one dynamic world. One arm enters the central work
area at a time. The arm attachments extend from the hand frames. The open
fingers remain on the three powered heads. Separate scratch data checks
approaches and carries. Live checks monitor arm contacts every 4 ms. The jaw
contacts, motion of both loose crossmembers, offcut falls and screw joint motion
are simulated. Only scratch data is repositioned for grasp prediction.

## Boundaries

The cut splits stock along two predefined interfaces. Completion releases
constraints between the blank and its end pieces. The weld enables two point
constraints per seam at the as-placed position relative to the fixed world,
which here represents the clamped rails. Each pass requires 11 tool-tip
samples within 2.5 mm of the target. These gates cannot establish continuous
tracking between samples. Sparks, glow and bead graphics illustrate the passes.

The driver provides a proximity-gated motor torque to a constrained helical
joint. A simulated stop and spin lock represent seating, and a point constraint
models thread engagement with the clamped rail. The socket does not transmit
torque via face contact. There is no loose-bolt feeder, heat transfer, weld
penetration, cutting physics, bolt preload, material failure or structural
rating. Use these measurements only for simulation logic.

## What the checks caught

The first torch housing interfered with the rear bar, and its initial parking
position blocked the next pickup. The final model extends the narrow nozzle and
parks the lance to the side. An open-loop driver approached too quickly. It now
follows measured screw travel.

The first two weld passes put both sets of anchors on one edge. The bar could
pivot about that line and rose 6.27 mm during the pull check. The revised robot
welds both edges. The simulated bolt stop initially allowed 1.34 mm of lift.
The model now locks rotation and uses a less compliant travel stop. This change
makes the check sensitive to assumed constraint stiffness. It provides no
independent strength evidence.

The final check clones the assembled state, applies 10 N upward to one
crossmember for 40 ms and repeats with just its rail connections disabled.
The connected displacement must stay below 1 mm and the disconnected copy
must rise more than 5 mm. Peak sampled rises in the attention run were
0.008 mm versus 23.39 mm for the rear and 0.003 mm versus 16.18 mm for the front.

| Controller | Simulated time | Maximum sampled path error | Result |
|---|---:|---:|---|
| Frozen attention | 78.108 s | 2.467 mm | Pass |
| Uniform | 78.016 s | 2.464 mm | Pass |

Both runs used the same process sequence and geometry. The learned part
weights the inverse kinematics update. All work allocation, waypoints and
process logic are programmed. No fallback or retraining was used. This is one
fixed job and gives no estimate of generalization to other fabrications.

Use the commands in the [README](../README.md) to regenerate the replay.
Add `--controller baseline` to the simulation command for the uniform run.
Run `uv run pytest -q tests/integration/test_fab.py` to exercise both.
