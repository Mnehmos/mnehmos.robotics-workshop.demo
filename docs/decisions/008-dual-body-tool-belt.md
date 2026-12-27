# ADR 008 · Dual-body tool-belt robot

**Status:** accepted for simulation · **Spec:** `specs/008-dual-body-tool-belt/`

## Layout

| Part | Choice |
|---|---|
| Base | Floor plate and mast; one lift (0.35 m travel) carries both torsos |
| Bodies | Two torsos 2.0 m apart, each turning 0.8 rad either way at the waist |
| Arms | Four vendored Pandas, base axis horizontal, 0.44 m above the belt |
| Belt | Four holsters per body: gripper hands in front, driver on the left hip, hook on the right |
| Belt height | 0.98 m above the floor with the lift down |
| Moving mass | About 194 kg above the lift, without belt tools |

Shoulder angle was picked by reach. With the arm base horizontal, every belt and beam pose had
clear solutions. Tilted 30° upward, the arms lost the far side of the hip holsters and the lower
beam pose. At 55° they lost the hip holsters and the beam altogether.

## Attachment point

Every tool carries the same square pommel: cap, neck, collar, shank. The wrist has a square
bore and two sliding pawls with sloped faces. Closing them wedges under the cap and pulls it
against the bore roof. The collar hangs on the holster's fork behind a 3.5 mm lip, so a tool is
lifted 8 mm and drawn outward to leave.

A weld switched on at contact would have been simpler. AGENTS.md rules out weld grasps, and a
weld would hide exactly the alignment errors a real tool changer has. The gripper hand is the
vendored Panda hand moved from the wrist onto the belt.

## What the simulation caught

- The first pawls had too shallow a slope and closed under the cap without lifting it.
- Short shanks let the driver body hit the fork while being lifted off.
- The servos sag about 1 mrad under a hand's weight. That put one hand 1.9 mm to the side, and it
  jammed on its fork. The controller now measures the sag at rest and cancels it, and leads its
  commands so corners are not rounded off. Seeds 0 and 5 are kept as regression cases.

## Limits

- The robot's own weight is cancelled in simulation, as in scenes 001 and 002. Tools and the
  beam have full weight. A real lift would need to carry roughly 2 kN before any payload.
- Poses are read from the simulator; there is no sensing.
- Gripper and driver motors run without a modeled power path through the wrist.
- The driver spins freely and the hook is only carried. Neither does work on a part yet.
- Contacts are slightly soft: a locked cap sinks up to about 0.8 mm into the bore roof.
- Collision checks sample the path; they are not a safety guarantee.
- The scene has its own script. It is not in the launcher menu, whose planner, reports, and
  sidebar assume wrench and socket storage.
