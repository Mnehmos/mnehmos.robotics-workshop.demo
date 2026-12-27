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

## Rod bracing

After the last roof beam, once the robot has backed out, the bay gets an X of two rods in each
side wall and each roof slope. Three sources set the order: rods belong in the first bay, walls
before roof ([NAVFAC steelworker manual](https://constructionmanuals.tpub.com/14251/css/Brace-Rods-209.htm)),
after its eave and roof beams are bolted, and taut but not over-tightened
([Buck Steel manual](https://www.bucksteel.com/wp-content/uploads/2017/06/Buck-Steel-Metal-Building-Installation-Manual.pdf)).
Matching diagonals show that a panel is square
([Mueller manual](https://www.manualsdir.com/manuals/546235/mueller-pre-fab.html?page=33)).

| Part | Choice |
|---|---|
| Rod | 3/4 in round steel. In the walls its ball ends bear on open brackets on the column webs; in the roof it goes through the web with a hillside washer and nut |
| Length | 5.44 m in the walls, 6.89 m in the roof |
| Model | A MuJoCo tendon with the stiffness of the real rod. It pulls and never pushes |
| Crossing | The two rods of an X are 3 in apart in the walls and 1.5 in the roof, so they pass each other |
| Before fitting | 10 mm of air around the whole rod, and diagonals within 3.2 mm of matching |
| Tight | 5 kN in each rod, both of a pair drawn up together |

The finished bay barely needs the rods here, because its steel and joints are perfectly rigid.
So the sway test takes away what a designer would not count on: the column nuts come off and the
roof beams may pivot on their bolts. A 5 kN push at one eave then moves it about 2 mm.
Without rods the same push tips it 0.63 m, where its feet jam on their anchor bolts.

Rod size, positions and tension are choices made here, not an engineered bracing design.

### The robot fits the left wall

With `--robot`, the two rods of the left wall are bodies with weight (about 27 kg each with their
fittings). The robot fits them with the tools it already carries. No rod is welded or placed.

1. The crane lifts a rod by two tees and lays it on the beam stands, one rod at a time, because a
   waiting rod would block the truck.
2. The robot's two inner hands hook it under two spools, 2 m apart. Both arms turn it to the
   slope of the wall together while the forklift carries it to the columns.
3. The robot squares the rod to the wall, takes it over the lips of its brackets and lets it down.
   Its weight holds it, so the hooks leave. It must rest on both brackets, the right way up and at
   the right slope, before the job goes on.
4. The outer hands swap to the bolt drivers and turn a hexagon head on each rod. Each turn draws
   the rod in 2 mm, and it gets harder to turn as the rod pulls. The gear does not run back, so
   the rod stays at 5 kN when the driver leaves. This took about 19 turns and 8.4 Nm.

The rods changed to suit the robot. A rod threaded through holes in two webs cannot be put in by
hands that stay outside the wall, so the walls use open brackets. A ball at each end beds into its
pocket at any slope, and square flats and a weight below the bar keep the rod from rolling. The
spools, lifting tees and geared take-up are inventions for this demo, not catalogue parts.

The other six rods still appear in place. The truck here only drives straight toward the left
wall, and its frame is too wide to pass between the columns. For the right wall it would have to
drive around the building. The roof rods lie 5 to 6 m up among the roof beams and are longer than
the hands can carry side by side, so they need a different way of holding them.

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

- One robot run stopped because the crane's clamp, already open, was still resting on the rafter it
  had just let go of, pressed 0.13 mm into it. Resting there is now allowed until it has lifted
  20 mm; touching anything else still stops the run.
- The new brackets at the column feet were in the way of a stabilizer foot at one roof beam
  position. On this site the forklift's legs now slide out 0.45 m instead of 0.60.
- A rod dropped from above its bracket lips can bounce out, so the forklift lowers it in.
- A rod with round ends rolled over in its brackets and took its tightener with it. Square flats
  helped, but a rod could still sit 8 degrees over, and the driver caught on its take-up. Its end
  had been rubbing on the bracket's back plate, and the lifting tees made it top-heavy. Ball ends,
  a set-back plate and a weight below the bar fixed it.
- A rod that hung a little askew could put one ball on the bracket's lip instead of behind it. The
  robot now squares it to the wall first, and the brackets have a flared mouth: a rod slides in
  from 10 mm off.
- Four arms hanging up their tools at once each planned a way round where the others were, not where
  they would end up, and one build stopped there. If no order works, each hand now goes home alone
  and clears the belt before the next one plans.
- With spring-centred side guides a column crept 5 mm in the clamp and leaned 1.2 mrad, which
  used up the anchor-hole clearance. The guides now lock in position.
- That lean also needed a roll axis on the wrist to correct it.
- Measuring the rafter from its design origin, 5 m below the steel, turned a small lean into a
  false yaw and a 1.9 mm bolt-hole miss. It is now measured at the bolt holes.
- The first truck position was too close: the boom could not shorten enough for the stands.

## Limits

- Bolts are point constraints at the outer rows of each pattern, or two per roof beam end. They
  have no preload or strength.
- The robot drives 16 of the 112 bolts, those on the left roof beams. The other 96 still connect by
  themselves once their holes line up: 48 where rafters meet columns, 16 at the ridges, 16 at the
  column feet and 16 on the right roof beams. The goal is for the robot to drive all of them.
- MuJoCo reports no near miss between two boxes that pass edge to edge, so the arm planner can
  leave less room around a tool holder than it intends. Real contact still stops the run.
- About 61 Nm only snugs a 3/4 in bolt. Final tightening is not done. The driver's reaction goes
  into the arm, and the bolts start in the beam rather than being picked up.
- Steel is rigid. Real rafters flex, and that dominates real fit-up.
- Positions are read from the simulator, standing in for a survey instrument.
- The crane's own weight is cancelled in its joints. The tipping check adds it back, using an
  assumed 19 t truck.
- With the robot, only delivery seeds 0 and 1 were run (`results-robot.json`).
- Only the left wall's two rods are fitted by the robot, and only with `--robot`. The others
  appear in place and are then tightened, without weight or sag, and are not solid once fitted.
  Their paths are checked for clearance only when they go in.
- A robot-fitted rod is one rigid bar. Its take-up shortens the tension-only tendon that carries
  the pull, not the bar itself. Bending of webs, brackets and rods is left out.
- With only column nuts off, the unbraced bay moved 13 mm under the same push instead of tipping,
  because rigid roof beams pry against their seats.
- For the unbraced half of the sway test the robot's rods are taken out along with their tension.
- Drill holes are modelled only in the column feet; elsewhere they are measured points.
