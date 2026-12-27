# ADR 008 · Dual-body tool-belt robot on a tracked carrier

**Status:** accepted for simulation · **Spec:** `specs/008-dual-body-tool-belt/`

## Layout (real metres)

| Part | Choice |
|---|---|
| Carrier | Two tracks 3.5 m long, 2.9 m wide overall, engine deck, tail counterweight, four outriggers |
| Mast | Twin columns; one lift with 0.7 m travel carries both torsos |
| Bodies | Two torsos 4.0 m apart, each turning 0.8 rad either way at the waist; belts 1.96 m up |
| Arms | Four, with the vendored Panda's shape and joints at twice the size |
| Belt | Four holsters per body: beam clamps in front, driver on the left hip, hook on the right |
| Mass | About 11.9 t in total, 3.4 t of it riding on the lift |

The first version used Pandas at their own size and lifted a light bar. A Panda is rated for 3 kg,
so no arrangement of four could hold a structural beam. Doubling lengths, with masses scaled by 8
and torque limits by 32, keeps the motion the same while making the arms strong enough. **No such
arm is on sale.** It stands in for an industrial arm, and its limits are assumptions.

Shoulder angle was picked by reach. With the arm base horizontal, every belt and beam pose had
clear solutions; tilted 30° or 55° upward the arms lost hip holsters and beam poses.

## Holding things

Every tool carries the same square pommel. The wrist has a square bore and two sliding pawls with
sloped faces that wedge under the pommel's cap and pull it tight. A weld switched on at contact
would be simpler, but AGENTS.md rules out weld grasps, and it would hide the alignment errors a
real tool changer has. There are no constraints of any kind in this model besides joints.

The beam clamp sits on the top flange and slides two toes under it. The beam's weight goes through
steel toes, not friction.

## The beam

W12x26 wide flange: 310 mm deep, 165 mm wide, 38.7 kg/m, 5.8 m long, about 224 kg or 56 kg per
arm. Just after the lift the busiest joint uses about 60 % of its assumed torque limit.

## What the simulation caught

- The first pawls had too shallow a slope and closed under the cap without lifting it.
- Short shanks let the driver body hit the fork while being lifted off.
- Servo sag put one hand 1.9 mm to the side, and it jammed on its fork. The controller now measures
  the sag at rest and cancels it. Seeds 0 and 5 are kept as regression cases.

## Limits

- The arms, torsos, and lift have their own weight cancelled, as in scenes 001 and 002. Tools and
  the beam have full weight. The joint loads above therefore leave out the arms' own weight.
- The carrier runs on a straight guide and is held upright by the model. The tracks and treads are
  visual; there is no ground contact, steering, slip, or slope. Whether it would tip is worked out
  from the masses, not simulated, and the outriggers carry no load. Its masses are assumptions.
- Armor on an arm is not checked against that same arm's bare links.
- Poses are read from the simulator; there is no sensing.
- The driver spins freely and the hook is only carried. Neither does work on a part yet.
- Nothing here is a structural, lifting, or safety rating.
- The scene has its own script and is not in the launcher menu, whose planner, reports, and sidebar
  assume wrench and socket storage.
