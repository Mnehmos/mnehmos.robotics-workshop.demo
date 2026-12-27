# ADR 008 · Dual-body tool-belt robot on an extended-reach forklift

**Status:** accepted for simulation · **Spec:** `specs/008-dual-body-tool-belt/`

## Layout (real metres)

| Part | Choice |
|---|---|
| Forklift | Four 1.2 m wheels, 3.0 m wheelbase, 2.5 m wide, cab beside the boom, two front stabilizers |
| Boom | Three sections, 3.3 to 7.8 m from hinge to forks; a levelling hinge keeps the forks flat |
| Girder | Sits on the forks and carries both torsos, 4.0 m apart; each turns 0.8 rad either way |
| Arms | Four, with the vendored Panda's shape and joints at twice the size |
| Belt | Four holsters per body: beam clamps in front, driver on the left hip, hook on the right |
| Mass | About 17.9 t, of which 3.8 t is on the forks |

The first version used Pandas at their own size and lifted a light bar. A Panda is rated for 3 kg,
so no arrangement of four could hold a structural beam. Doubling lengths, with masses scaled by 8
and torque limits by 32, keeps the motion the same while making the arms strong enough. **No such
arm is on sale.** It stands in for an industrial arm, and its limits are assumptions.

The second version stood on a tracked carrier with a 0.7 m lift. That could not reach a roof. A
taller mast was tried, but a mast has to drive in directly under its load. The reach forklift was
the owner's suggestion: it lifts as high and also reaches 3 m past its front.

## Setting roof beams

The beams are longer than the gap between the frames, so they cannot be raised from inside the
bay. The robot raises one outside the eave, drives in with the beam and both bodies above the
rafters, puts its stabilizers down, reaches out, and lowers. The boom runs along the middle of the
bay, so the beam nearest the ridge goes first and the eave last.

The two frames in this scene are plain stand-ins with a flat seat at each beam position. Their
heights and spacing come from the metal building model, which owns the real steel.

## Holding things

Every tool carries the same square pommel. The wrist has a square bore and two sliding pawls with
sloped faces that wedge under the pommel's cap and pull it tight. A weld switched on at contact
would be simpler, but AGENTS.md rules out weld grasps, and it would hide the alignment errors a
real tool changer has. There are no constraints of any kind in this model besides joints.

The beam clamp sits on the top flange and slides two toes under it, to a width set by the beam's
section. The beam's weight goes through steel toes, not friction.

| Job | Beam | Weight | Busiest joint just after the lift |
|---|---|---|---|
| Bench | W12x26, 5.8 m | 224 kg | about 60 % of its assumed torque limit |
| Roof | W8x10, 4.83 m | 72 kg | about 20 % |

## What the simulation caught

- The first pawls had too shallow a slope and closed under the cap without lifting it.
- Short shanks let the driver body hit the fork while being lifted off.
- Servo sag put one hand 1.9 mm to the side, and it jammed on its fork. The controller now measures
  the sag at rest and cancels it. Bench seeds 0 and 5 are kept as regression cases.
- A clamp can slide up to 3.4 mm in its bore as the arm turns over, which hung two clamps crooked.
  The controller now measures the clamp again at the belt and corrects the last stretch. Roof seeds
  4 and 7 are kept as regression cases.
- A stabilizer foot met a beam stand when the boom reached out only 2 m for the eave beam.

## Limits

- The robot, girder, and boom have their own weight cancelled, as in scenes 001 and 002. Tools and
  beams have full weight. The joint loads above therefore leave out the arms' own weight.
- The forklift slides on a straight guide and is held upright by the model. Wheels turn but carry
  nothing; there is no steering, slip, or slope. Whether it would tip is worked out from the masses,
  not simulated, and the stabilizers carry no load. Its masses are assumptions.
- The boom is rigid. Bending, hydraulics, and the forks' hold on the girder are not modelled.
- A roof beam lands within 1 mm across the building, but keeps whatever offset it had on its
  stands: up to 26 mm along and 8 mrad of skew in the recorded runs. Bolting needs an alignment step.
- Armor on an arm is not checked against that same arm's bare links.
- Poses are read from the simulator; there is no sensing.
- The driver spins freely and the hook is only carried. Neither does work on a part yet.
- Nothing here is a structural, lifting, or safety rating.
- The scene has its own script and is not in the launcher menu, whose planner, reports, and sidebar
  assume wrench and socket storage.
