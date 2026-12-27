# ADR 009 · First-bay erection

**Status:** accepted for simulation · **Spec:** `specs/009-first-bay-erection/`

## Order of work

For each frame: left column, right column, both half-rafters onto ground stands, peak bolted,
then the joined rafter lifted into place. Eave and roof beams follow, eave first. Two sources
shaped this. [Mueller's manual](https://www.manualsdir.com/manuals/546235/mueller-pre-fab.html?page=24)
stands columns first and stresses finishing and plumbing the first bay.
[OSHA 1926.758](https://www.osha.gov/etools/steel-erection/metal-buildings) asks for four
anchor bolts per column and at least half the frame bolts in before the hoist lets go.

## Weights

| Piece | Count | Each |
|---|---:|---:|
| Column | 4 | 655 kg |
| Half-rafter | 4 | 662 kg |
| Joined rafter (heaviest lift) | 2 | 1,323 kg |
| W8x10 roof beam, 4.83 m | 8 | 71 kg |

The main pieces are too heavy for the dual-body robot (about 225 kg), so a crane sets them.
Roof beams are within its range, so with `--robot` it sets the four on the left half.

## Stand-in crane

Three boom sections reach 13.8 m. A levelling joint and a
rigid mast carry a three-axis wrist and a spreader with two clamp heads. Rigid handling avoids
load swing. Hooks close under the flange and pull it onto a shoe; side guides centre it. The
crane is a placeholder: it can be replaced by the project's own carrier design.

The roof beam section, the level seats under the beams, the 1 mm peak gap, and the 1.5 mm knee
gaps are choices made here. E40 left the roof members open.

## Two machines on one site

`first_bay.py` attaches the robot and its forklift (ADR 008) to this site in one MuJoCo model.
The crane lays each roof beam on two stands outside the left eave. The robot picks it up with
four clamps, raises it, drives in over the rafters, and measures the bolt holes 5 cm above the
seats. It corrects across the building with the boom, and along it and in turn with its four
arms, then lowers. The joints are accepted by the same gate as the crane's while it still holds
the beam. Meanwhile the crane sets the matching beam on the right.

- **Ridge first on the left.** The forklift boom runs down the middle of the bay, so beams
  already set nearer the eave would block it.
- **Taking turns.** The crane feeds the stands only while the robot is parked. The robot enters
  the bay only once the crane has crossed over. Any contact between the two stops the run.
- **One clock.** Each machine has its own thread, and physics advances only when both have given
  their commands, so neither thread can run ahead.
- The stands stand 10.5 m from the centreline. Closer in, the crane's boom would have to pass
  through a standing column. This needed 13.8 m of boom.
- For the eave beam the forklift reaches 2.0 m instead of 3.0 m, so it parks further in. At full
  reach its front stabilizers came down on the beam stands.
- The robot's lift check accepts one bearing jaw per hand on this site. Its own scene asks for
  both, but a stiff beam in four hands momentarily unloads one jaw.

## What the simulation caught

- With spring-centred side guides a column crept 5 mm in the clamp and leaned 1.2 mrad, which
  used up the anchor-hole clearance. The guides now lock in position.
- That lean also needed a roll axis on the wrist to correct it.
- Measuring the rafter from its design origin, 5 m below the steel, turned a small lean into a
  false yaw and a 1.9 mm bolt-hole miss. It is now measured at the bolt holes.
- The first truck position was too close: the boom could not shorten enough for the stands.

## Limits

- Bolts are point constraints at the outer rows of each pattern, or two per roof beam end. They
  have no preload or strength. Nobody is shown installing them; the robot's driver stays on its
  belt.
- Steel is rigid. Real rafters flex, and that dominates real fit-up.
- Positions are read from the simulator, standing in for a survey instrument.
- The crane's own weight is cancelled in its joints. The tipping check adds it back, using an
  assumed 19 t truck.
- With the robot, only delivery seeds 0 and 1 were run (`results-robot.json`).
- There is no rod bracing yet. The bay stands on its rigid bolted joints alone.
- Drill holes are modelled only in the column feet; elsewhere they are measured points.
