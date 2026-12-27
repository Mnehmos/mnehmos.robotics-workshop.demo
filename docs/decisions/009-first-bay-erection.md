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
arms, then lowers, and bolts the beam down. Meanwhile the crane sets the matching beam on the
right.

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

## Robot bolting

With the beam on its seats, the two inner hands keep hold. The two outer hands hang their clamps
on the belts, take drivers, and run in the bolts, one at each end at a time.

| Part | Choice |
|---|---|
| Bolt | 3/4 in, waiting six turns out of the beam's lower flange, with a real hexagonal head |
| Thread | A joint coupling: one inch of travel per ten turns. Pushing does not move it |
| Driver | Hex socket with 1.2 mm of play a side, on a nose sprung over 40 mm |
| Tight | Six turns made and the driver stalled at 45 Nm or more (it stalls near 61) |

The socket turns the bolt by contact alone. Before each bolt the robot measures the socket's tip,
because a tool sits a few millimetres loose in its bore, and squares the flats. The arm then goes
to its final height and stays there while the spring follows the bolt down.

A bolt fixes its own point once it is tight, after the same fit check as every other joint. The
joint counts when both of its bolts are in.

- **Coped beam ends.** A straight driver cannot reach a bolt under the top flange, so all eight
  roof beams have that flange cut back 158 mm at each end.
- **Drivers on the outer hips.** On this site body B wears its driver on the right instead of the
  left, so each driver is next to its own end of the beam.
- The outer clamps grip 50 mm further in than in ADR 008, because the flange now ends sooner.
  Any further in and the left hand struggled to reach the beam on its stands.

## What the simulation caught

- Bolting pushed the beam 4 mm sideways when both bolts were joined only at the end, because
  bolt shanks do not bear on their holes here. Each bolt now holds from the moment it is tight.
- Turning the socket while pressing it on a bolt head walked it 3 mm off. It is now squared up
  first and pressed on without turning.
- Sockets still missed some bolt heads, because the seated beam can creep about 2 mm while the
  tools are being aimed. The bolt is now measured again before every correction. If a socket still
  misses, the robot lifts off and retries, and each bolt's receipt records how many tries it took.
- Several runs stopped because an arm had been given a posture with a joint almost at its stop, so
  it could not make the small move that came next. On this site postures keep 0.12 rad in reserve.
- At the eave, an arm posture that reached the bolt from above could not follow it down. The whole
  way down is now planned before the arm moves.

- With spring-centred side guides a column crept 5 mm in the clamp and leaned 1.2 mrad, which
  used up the anchor-hole clearance. The guides now lock in position.
- That lean also needed a roll axis on the wrist to correct it.
- Measuring the rafter from its design origin, 5 m below the steel, turned a small lean into a
  false yaw and a 1.9 mm bolt-hole miss. It is now measured at the bolt holes.
- The first truck position was too close: the boom could not shorten enough for the stands.

## Limits

- Bolts are point constraints at the outer rows of each pattern, or two per roof beam end. They
  have no preload or strength. The robot drives the 16 on the left roof beams. The rest,
  including the crane's roof beams, are fixed without anyone shown installing them.
- About 61 Nm only snugs a 3/4 in bolt. Final tightening is not done. The driver's reaction goes
  into the arm, and the bolts start in the beam rather than being picked up.
- Steel is rigid. Real rafters flex, and that dominates real fit-up.
- Positions are read from the simulator, standing in for a survey instrument.
- The crane's own weight is cancelled in its joints. The tipping check adds it back, using an
  assumed 19 t truck.
- With the robot, only delivery seeds 0 and 1 were run (`results-robot.json`).
- There is no rod bracing yet. The bay stands on its rigid bolted joints alone.
- Drill holes are modelled only in the column feet; elsewhere they are measured points.
