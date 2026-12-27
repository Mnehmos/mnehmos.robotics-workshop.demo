# Feature Specification: Dual-body tool-belt robot

**Request (2026-12-27):** "design a dual bodied robot with a tool belt and two hand
attachment points each in the simulation we've been working within."

**Reading used:** one robot with two torsos. Each torso has its own tool belt and two arms,
and each arm ends in an attachment point that takes interchangeable hands.

## Observable capability

The robot equips itself from its belts, does one job that needs both bodies, then changes to
its other tools and puts everything back.

## Requirements

- **FR-001** Two torsos share one floor-mounted lift; each also turns at the waist.
- **FR-002** Each torso has a belt with four holsters: two gripper hands, a driver, a hook.
- **FR-003** Each wrist can lock onto and release any tool made with the shared pommel.
- **FR-004** Tools are free bodies under gravity. Only contact may hold one to a wrist or a
  belt: no weld, connect, or other constraint, and no pose writing after reset.
- **FR-005** An attach counts only if both pawls bear on the tool, the cap sits within 1 mm of
  the bore roof, 2 mm of centre, and 20 mrad of square, and the holster no longer touches it.
- **FR-006** A return counts only if the tool rests on its own holster within 3 mm and 30 mrad
  and is still.
- **FR-007** The beam lift counts only if all eight fingers bear on the beam, both stands are
  clear, the rise is within 10 mm of the command, and the beam stays level within 20 mrad.
- **FR-008** Any unplanned contact by an arm or carried tool stops the run with a named error.
- **FR-009** Belt tool and beam starting poses are seeded; a run is replayable by its seed.

## Success criteria

- **SC-001** Seeds 0 to 7 complete the whole sequence. Evidence: `results.json`.
- **SC-002** With the pawls opened, a held hand falls (negative control in the tests).

## Out of scope

Walking or driving, perception, hardware, tool power and data through the wrist, tightening
real fasteners, prying with the hook, and structural rating.
