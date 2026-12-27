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
The roof beams, alignment, and bolting are within its range and are its intended job here.

## Stand-in crane

Three boom sections reach 12.2 m. A levelling joint and a
rigid mast carry a three-axis wrist and a spreader with two clamp heads. Rigid handling avoids
load swing. Hooks close under the flange and pull it onto a shoe; side guides centre it. The
crane is a placeholder: it can be replaced by the project's own carrier design.

The roof beam section, the level seats under the beams, the 1 mm peak gap, and the 1.5 mm knee
gaps are choices made here. E40 left the roof members open.

## What the simulation caught

- With spring-centred side guides a column crept 5 mm in the clamp and leaned 1.2 mrad, which
  used up the anchor-hole clearance. The guides now lock in position.
- That lean also needed a roll axis on the wrist to correct it.
- Measuring the rafter from its design origin, 5 m below the steel, turned a small lean into a
  false yaw and a 1.9 mm bolt-hole miss. It is now measured at the bolt holes.
- The first truck position was too close: the boom could not shorten enough for the stands.

## Limits

- Bolts are point constraints at the outer rows of each pattern, or two per roof beam end. They
  have no preload or strength. Nobody is shown installing them.
- Steel is rigid. Real rafters flex, and that dominates real fit-up.
- Positions are read from the simulator, standing in for a survey instrument.
- The crane's own weight is cancelled in its joints. The tipping check adds it back, using an
  assumed 19 t truck.
- There is no rod bracing yet. The bay stands on its rigid bolted joints alone.
- Drill holes are modelled only in the column feet; elsewhere they are measured points.
