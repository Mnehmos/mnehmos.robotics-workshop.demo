# Feature Specification: First-bay erection

**Request (2026-12-27):** "we should continue our metal building fab demo."

**Reading used:** take the E40 portal frame, so far a CAD fit study on branch
`codex/spatial-attention-ik`, and erect its first bay at full scale under physics.

## Observable capability

A crane takes 16 pieces of steel from their delivery racks and builds two portal frames
joined by eight roof beams. The result stands with the crane let go.

## Requirements

- **FR-001** Main steel uses the E40 dimensions and real steel density.
- **FR-002** Steel is lifted by clamp contact and friction only. No constraint joins steel to
  the crane, and no live pose is written after reset.
- **FR-003** Each column foot drops over four modelled anchor bolts through real holes.
- **FR-004** Each rafter is joined at the peak on ground stands, then lifted whole between the
  standing columns.
- **FR-005** A joint is bolted only if its live hole offsets fit the clearance: 1.6 mm at the
  knees and peak, 3.2 mm at column feet and slotted roof beam seats, gap at most 4 mm.
- **FR-006** Bolted parts are joined where they sit. Bolting never moves steel into place.
- **FR-007** The clamp lets go only after the joints it is holding are bolted.
- **FR-008** All six clamp pads must bear before travel. Any unplanned contact by the crane or
  the carried steel stops the run with a named error.
- **FR-009** The crane's combined centre of gravity must stay inside its outriggers.
- **FR-010** Delivery positions vary by seed (8 mm, 1 mrad).

- **FR-011** With the robot on site, crane and robot share one physics state. The robot sets the
  four left roof beams from beams the crane hands over, and the crane sets the right four.
- **FR-012** The robot measures bolt-hole offsets above the seats and corrects them before
  lowering. Its beams pass the same bolting gate, and it lets go only after both ends are bolted.
- **FR-013** Contact between the two machines, or between either and unrelated steel, stops the run.
  So does a beam or rod in the robot's hands touching anything but those hands and its own seats.
- **FR-014** The robot drives its own roof bolts with drivers from its belts. The socket turns a
  bolt by contact, and a bolt counts only after six turns and a stall torque of at least 45 Nm.

- **FR-015** After the roof beams, an X of rods goes into both side walls and then both roof
  slopes. A rod goes in only with a clear path and a square panel, and it can only pull.
- **FR-016** With the robot, the left wall's two rods are solid bodies the crane hands over. The
  robot hangs each in its brackets by contact and turns its take-up until it pulls 5 kN.

## Acceptance

- **SC-001** Seeds 0 to 3 bolt all 26 joints. Evidence: `results.json`.
- **SC-002** A 2 kN push at one eave, along the building, moves the finished bay under 5 mm.
- **SC-003** The same push with every bolt removed moves it over 50 mm (negative control).
- **SC-004** With the robot, seeds 0 and 1 bolt all 26 joints, the robot drives 16 bolts tight,
  and every belt tool returns to its holster. Evidence: `results-robot.json`.

- **SC-005** All eight rods end tight at 5 kN within 5 %, and tightening moves no steel by 1 mm.
  The run fails otherwise. Tension is measured again after the finished bay has settled.
- **SC-006** With column nuts off and roof beams free to pivot, a 5 kN push at one eave moves the
  braced bay under 10 mm. Without rods the same push tips it over 200 mm (negative control).
- **SC-007** With the robot, seeds 0 and 1 end with both left wall rods resting in their brackets,
  tight to 5 kN within 5 % by turning alone. Evidence: `robot_receipts` in `results-robot.json`.

## Out of scope

Structural rating, bolt preload, wind, girts, panels, anchor and weld design,
sensing, and any claim that this is a safe erection procedure.
