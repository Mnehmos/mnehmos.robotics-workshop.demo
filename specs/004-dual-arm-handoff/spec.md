# Feature Specification: Simultaneous dual-arm cleanup with handoffs

**Feature Branch**: `004-dual-arm-handoff`

**Created**: 2026-09-13

**Status**: Draft

**Input**: User description: "Rework scene 002 so both arms move truly simultaneously and cooperate: tools spawn where only the non-storing arm can reach, so that arm stages them on a shared handoff zone for the storing arm to put away; fix the storage and reach defects so the full catalog cleanup completes."

## Clarifications

### Session 2026-09-13

- Q: How does a tool pass from the arm that can reach it to the arm that can store it? → A: Through a shared staging zone (a handoff pad both arms can reach). The reaching arm sets the tool down; the storing arm picks it up. Direct mid-air handover is out of scope.
- Q: Where does the cooperative cleanup live? → A: Scene 002 is reworked in place; no new scene is added.
- Q: Should the arms take turns or move together? → A: True simultaneous motion. Turn-taking (one arm moving at a time) was explicitly rejected.
- Q: Why now? → A: In the current scene 002 the cleanup stops after one tool, and the second arm never moves; the operator wants to see both arms working together to clean the station.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - The expanded workshop gets fully cleaned up (Priority: P1)

An operator starts scene 002 from a seeded scatter and watches every tool in the declared catalog end up physically stored in its correct holder, with the run reporting verified success.

**Why this priority**: Nothing else is demonstrable while the cleanup cannot finish. Today a seeded run stops after 1 of 37 tools, and in isolation only 15 of 37 tools can be stored at all.

**Independent Test**: Run a seeded scene-002 cleanup (even with only one arm moving at a time) and confirm every catalog tool verifies stored and stays stored after settling.

**Acceptance Scenarios**:

1. **Given** a seeded scene-002 scatter, **When** the cleanup runs, **Then** every catalog tool is verified in its holder and the run reports success.
2. **Given** any single catalog tool resting at a legal spawn position, **When** an arm stores it, **Then** storage verifies for its holder kind (wall peg, bench slot, or rail post).
3. **Given** a released tool that is still swinging or settling, **When** storage is judged, **Then** the system waits a bounded time for the tool to come to rest first, and reports an honest failure if it never does.

---

### User Story 2 - Both arms work at the same time (Priority: P2)

An operator watches both arms moving at the same moment, each on its own task, without touching each other or anything they should not, and the cleanup finishes noticeably sooner than one arm at a time.

**Why this priority**: Simultaneous cooperation is the capability the operator asked to see; it builds on a cleanup that can finish (story 1).

**Independent Test**: Run a seeded cleanup and confirm from the run evidence that both arms were in motion simultaneously for a substantial share of the run, with zero unintended contacts and verified completion.

**Acceptance Scenarios**:

1. **Given** both arms have work, **When** the cleanup runs, **Then** both arms are in motion at the same time for a substantial share of the run.
2. **Given** a planned motion of one arm would conflict with the other arm's current or in-progress motion, **When** the conflict is found before motion, **Then** that arm waits or chooses other work, and no contact between the arms occurs.
3. **Given** one arm fails an action, **When** the failure occurs, **Then** the whole run stops safely with both arms holding position, and an honest failure report preserves the seed.
4. **Given** a run in progress, **When** the operator pauses, cancels, resets, changes speed, records, or closes the viewer, **Then** both arms respond together.

---

### User Story 3 - Tools one arm cannot store are handed off (Priority: P3)

Tools are scattered so that many rest where only the arm that cannot store them can reach. That arm picks such a tool up and sets it on a shared handoff pad; the storing arm collects it from the pad and puts it away.

**Why this priority**: Handoffs make the cooperation visible and necessary rather than coincidental; they depend on a completable cleanup (story 1) and are most compelling with simultaneous motion (story 2), but can be verified on their own.

**Independent Test**: Run a seeded cleanup whose scatter contains tools outside their storing arm's reach, and confirm each such tool was staged on the pad by one arm and stored by the other, verified.

**Acceptance Scenarios**:

1. **Given** a tool resting outside its storing arm's reach but inside the other arm's reach, **When** the cleanup runs, **Then** the reaching arm places it on the handoff pad and the storing arm then stores it.
2. **Given** every handoff spot is occupied or reserved, **When** another tool needs staging, **Then** the staging arm does other work or waits; it never places a tool onto an occupied spot or onto another tool.
3. **Given** both arms need the handoff zone at the same time, **When** they approach, **Then** only one arm operates inside the zone at a time.
4. **Given** a tool resting on the handoff pad, **When** the world is observed, **Then** that tool is never counted as stored.

---

### User Story 4 - The audience can see what each arm is doing (Priority: P4)

The viewer shows each arm's current action and the handoff activity, so an audience understands the cooperation while it happens and in recordings.

**Why this priority**: Presentation of a capability that already works (stories 1–3).

**Independent Test**: Launch the viewer on scene 002, start a run, and confirm the display shows two independently updating per-arm actions and handoff progress; a recording captures the same.

**Acceptance Scenarios**:

1. **Given** a run in progress, **When** the operator looks at the sidebar, **Then** each arm's current action is shown separately and updates independently.
2. **Given** handoffs are occurring, **When** the operator looks at the display, **Then** handoff progress is visible (tools staged and collected).

---

### Edge Cases

- A seed for which no legal scatter exists → honest layout error that preserves the seed; no partial scene.
- A tool is nudged by an arm onto the handoff pad, off the bench, or out of every arm's reach → the world is re-observed; an unreachable tool ends the run with an honest failure.
- A tool that ends up within reach of both arms → the storing arm handles it directly; no handoff is invented.
- A tool within reach of neither arm → legal spawns must never produce this; if it happens anyway, the run fails honestly.
- The second arm is still deploying from its stowed position when the first arm starts work → the first arm may work only where the deploy motion is clear.
- A grasp is lost mid-transfer by one arm while the other is moving → the run stops safely; the other arm holds position.
- Cancel or viewer close during a handoff → both arms stop; the report is saved with the tool's actual location.
- Both arms waiting on each other with work remaining → a bounded wait ends in an honest failure, never an endless stall.
- Scene 001 → unaffected; it behaves exactly as before.

## Requirements *(mandatory)*

### Functional Requirements

- **FR-001**: A seeded scene-002 cleanup MUST end either with every declared catalog tool released, stable, and verified in its assigned holder (per holder kind), or with an honest failure report that preserves the seed.
- **FR-002**: Every catalog tool MUST be storable in its assigned holder from every legal spawn region, for all three holder kinds, including long tools on wall pegs; every bench-slot tool MUST have its own distinct slot.
- **FR-003**: Storage verification after release MUST allow a bounded settling period for the tool to come to rest before judging the result.
- **FR-004**: Every legal spawn position MUST be pickable by at least one arm and MUST keep a safe standoff from walls, storage units, and the handoff pad.
- **FR-005**: Both arms MUST be able to execute motions during the same simulated time; alternating turns do not satisfy this requirement.
- **FR-006**: Before any motion starts, the system MUST check it against the other arm's current pose and in-progress motion; a conflicting motion MUST wait or be declined before any contact can occur.
- **FR-007**: Unintended contacts (arm–arm, arm–environment, arm–non-target tool) MUST stay rejected throughout simultaneous motion; any detection MUST stop the whole run safely.
- **FR-008**: Scene 002 MUST provide a shared handoff pad reachable by both arms, with a declared number of staging spots.
- **FR-009**: The scene-002 scatter MUST place a declared share of the catalog where only the non-storing arm can reach, so those tools require a handoff.
- **FR-010**: An arm MUST be able to stage a held tool onto a free handoff spot as a validated, physically verified action; a staged tool MUST never be reported as stored.
- **FR-011**: At most one arm MUST operate inside the shared handoff zone at a time.
- **FR-012**: Each arm MUST re-observe the world before each of its actions; every tool MUST be claimed by at most one arm at a time; the cleanup MUST always either progress or fail honestly after a bounded wait.
- **FR-013**: An arm's grasp bookkeeping MUST only change at that arm's own action boundaries; observation by the other arm or by the display MUST never alter it.
- **FR-014**: Pause, cancel, reset, speed changes, recording, and closing the viewer MUST apply to both arms together.
- **FR-015**: Run reports MUST record each action with its arm, each arm's motion time intervals (so simultaneity is auditable), every handoff (tool, staging arm, collecting arm, times), and the final verification.
- **FR-016**: Scene 001 behavior, run reports, and command lines MUST remain unchanged, including identical results for the same seed.
- **FR-017**: The project constitution MUST be amended to declare scene 002's new bounds (handoff pad, simultaneous motion) and the staging capability, recording the behavior change, affected verification, and compatibility; the scene-002 requirements that mandated serialized shared-zone motion and excluded arm-to-arm handoffs are superseded by this specification.
- **FR-018**: The viewer MUST show each arm's current action separately and make handoff progress visible.

### Key Entities *(include if feature involves data)*

- **Handoff pad**: A shared surface both arms can reach, divided into staging spots. Each spot is free, reserved by an arm, or occupied by a tool. Tools on the pad are in transit, never stored.
- **Arm job**: One tool assigned to one arm with a purpose — store directly, stage for the other arm, or collect from the pad and store. A job claims its tool (and any staging spot) until it finishes or fails.
- **Motion interval**: The simulated start and end time of each arm motion, used for conflict checks and as evidence of simultaneity.
- **Handoff event**: A tool, the arm that staged it, the arm that collected it, and the staging and collection times.
- **Scatter profile (scene 002)**: Per-arm spawn regions, standoffs from walls, storage, and pad, and the declared share of tools that require a handoff.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: For each of three preserved demonstration seeds (0, 1, 7), a scene-002 cleanup finishes with all 37 catalog tools verified stored, and they remain verified after a further one second of settling.
- **SC-002**: Each of those seeded runs completes at least 8 handoffs (staged by one arm, stored by the other).
- **SC-003**: In each of those runs, both arms are moving at the same time for at least 40% of the total time during which either arm is moving.
- **SC-004**: Zero unintended contacts occur in every verified run; every failed run reports its seed and reason.
- **SC-005**: For the same seed, the simulated cleanup time with simultaneous motion is at least 30% shorter than executing one arm at a time.
- **SC-006**: Isolated storage of every catalog tool succeeds from each legal spawn region (37 of 37).
- **SC-007**: At 1× speed on the reference development machine, the interactive viewer keeps at least 30 frames per second during the dual-arm cleanup.
- **SC-008**: Scene 001's existing acceptance still passes unchanged (its four seeded cleanups store 6 of 6 with identical results).

## Assumptions

- Handoff happens only through the staging pad; mid-air handover between grippers is a possible later feature and out of scope here.
- Scene 001 stays single-arm, and one motion at a time there.
- The clutter (piles) scatter profile remains out of scope; this feature targets the clear scatter. The clutter menu entry is not required to complete.
- The scene-002 catalog stays as currently declared (37 tools, including the levels and pry bars from feature 003); storage geometry and placement may be adjusted so every tool is physically storable.
- Both arm mounts stay where they are; the handoff pad sits in the region where the two arms' reach overlaps.
- All results are local simulation results on the development machine; hosted CI and hardware are not part of this feature's claims.
- Feature 003 (tool booth) is being developed concurrently and shares scene-002 files; edits must be coordinated.
