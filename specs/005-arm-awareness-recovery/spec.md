# Feature Specification: Dynamic arm awareness, collision prediction, and recovery

**Feature Branch**: `005-arm-awareness-recovery`

**Created**: 2026-09-13

**Status**: Draft

**Input**: User description: "We really need that dynamic detection: make the arms aware of each other and of the world, reactive to emergencies where a collision is predicted or detected, with recovery instead of failure. Layers: shared intent between the arms; continuous separation monitoring that slows and yields; emergency handling that freezes, classifies, backs out, and replans; task-level recovery for deadlocks, disturbed tools, and regrasps. Every recovery is reported. Measure it with a multi-seed reliability sweep."

## Context

Scene 002 (feature 004) now completes full cleanups on some seeds, but reliability rests on
fixed rules and hard stops. A one-arm-at-a-time area around the handoff pad, fixed waits, and a
retract-and-turn fallback prevent some conflicts; anything they miss ends the run. Evidence from
feature 004:

- Each seed failed on a new, different event: arms blocking each other at the pad, an idle arm
  keeping the pad area, a carried level knocking a stored wrench into its neighbour (the wrench
  never settled), stored wrenches touching across peg rows, and a finger striking the bench
  beside the lower peg row.
- Both arms moved at the same time for only 31–38 % of motion time (target 40 %), because the
  pad area serializes traffic.
- A run that detects any unintended contact stops, even when both arms could safely back away
  and continue.

## Clarifications

### Session 2026-09-13

- Q: Rules or dynamic behavior? → A: Layered. Rules decide priority, recovery steps, bounds,
  and when to give up; motion adapts continuously (slow down, yield, stop) along already
  verified paths.
- Q: Which unintended contacts may be recovered from instead of failing the run? → A:
  Prevention first, then a narrow recovery set (options A + B). Predicted near-misses are
  always handled by slowing, yielding, and replanning. Of actual contacts, only arm–arm
  contact, a carried tool bumping another tool, and a stored tool knocked out of its holder
  are recovered from. Robot contact with the bench, wall, or storage, and any contact deeper
  than the recovery depth limit, end the run honestly.
- Q: Should an ordinary failed job (a placement or staging that does not verify, no IK
  solution, a path that stays blocked) still end the run? → A: No. A failed job is a blocker:
  only that arm withdraws, the world is re-observed, and the work is retried within bounds
  while the other arm keeps working. Awareness, dynamic movement, and retry stay on.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - The arms see each other coming and give way (Priority: P1)

While both arms work, each arm knows where the other arm (and anything either arm carries) is
now and is about to be. When they approach each other, or an arm approaches the bench, the wall,
or stored tools closer than is safe, the arm slows, the lower-priority arm yields, and both carry
on once there is room — without touching and without stopping the run.

**Why this priority**: Preventing contact is cheaper and safer than recovering from it, and it
removes most of the failure classes seen in feature 004. It also lets the arms share more of the
workspace at once.

**Independent Test**: Run forced-conflict scenarios in which the two arms are given crossing or
converging motions (and an arm is given a path that grazes storage or the bench), and confirm
each completes with no unintended contact, the separation never drops below the stop distance,
and the run evidence shows which arm slowed or yielded and when.

**Acceptance Scenarios**:

1. **Given** both arms moving on paths that would bring them within the caution distance, **When**
   they approach, **Then** the lower-priority arm slows along its planned path and stops if needed,
   the other arm proceeds, and the yielding arm resumes once separation recovers.
2. **Given** an arm carrying a tool past stored tools, **When** the carried tool or the gripper
   comes within the caution distance of them, **Then** the arm slows or stops before contact, and a
   stored tool is never struck.
3. **Given** an arm whose motion brings a finger or hand toward the bench or wall, **When**
   clearance falls below the caution distance, **Then** the arm slows, and if the motion cannot
   complete without contact it stops and replans instead of touching.
4. **Given** both arms want the handoff pad, **When** each publishes its intended motion, **Then**
   the arm without priority plans around the other's reserved motion instead of standing in its
   path.

---

### User Story 2 - Emergencies are recovered from, not just stopped (Priority: P2)

When something unintended happens anyway — a predicted collision that slowing cannot avoid, an
actual unintended contact, a disturbed tool, or two arms waiting on each other — the system
freezes the affected motion, works out what happened, backs away safely, looks at the world
again, and replans. If recovery does not succeed within its bounds, the run stops honestly,
naming what happened.

**Why this priority**: The rare event that slips past prevention should cost a few seconds, not
the whole run. Recovery depends on the awareness of story 1.

**Independent Test**: Run forced-emergency scenarios (arms placed in a mutual wait; a stored tool
disturbed mid-run; an injected contact within the recoverable classes; a contact outside them)
and confirm the recoverable ones finish verified with the incident reported, and the others stop
with an honest failure naming the incident.

**Acceptance Scenarios**:

1. **Given** an unintended contact of a recoverable class, **When** it is detected, **Then** both
   arms freeze, the contact is classified, the lower-priority arm backs out along its own recent
   path, the world is re-observed, remaining work is replanned, and the run continues.
2. **Given** both arms waiting on each other, **When** neither can progress for the deadlock window,
   **Then** the deadlock is detected and resolved by priority (one arm withdraws to a clear pose),
   and both continue.
3. **Given** a stored tool knocked out of verification by an event, **When** it is detected,
   **Then** the tool is re-queued for storage if an arm can pick it, or the run ends honestly naming
   the tool if no arm can reach it.
4. **Given** a recovery that fails or repeats beyond its bound, **When** the bound is reached,
   **Then** the run stops, both arms hold position, and the report names the incident, the attempts,
   and why recovery was abandoned.
5. **Given** any recovery, **When** the run ends, **Then** the report lists the incident (type, time,
   arms, tools, action taken, outcome); a recovered run is never reported as incident-free.

---

### User Story 3 - Reliability is measured across many seeds (Priority: P3)

The operator runs a sweep over a set of seeds and sees how often the full cleanup completes, how
much of the time both arms move together, and what incidents occurred, so improvements and
regressions are judged by numbers rather than single runs.

**Why this priority**: Stories 1–2 are only proven by breadth; the sweep provides the evidence and
guards against regressions.

**Independent Test**: Run the sweep on the declared seed set and confirm it produces a summary with
per-seed outcome, stored count, simultaneity, handoffs, run time, and incidents, plus totals that
can be compared between sweeps.

**Acceptance Scenarios**:

1. **Given** a seed set, **When** the sweep runs, **Then** each seed's outcome, stored count,
   simultaneity, handoffs, run time, and incidents are recorded with a replay command.
2. **Given** two sweep summaries, **When** compared, **Then** changes in success rate, simultaneity,
   and incident counts by type are visible.

---

### User Story 4 - The audience can see the arms react (Priority: P4)

Watching the viewer or a recording, the audience can tell when an arm slows, yields, stops for
safety, or recovers, and what the incident was.

**Why this priority**: Presentation of the capabilities in stories 1–2; it makes the behavior legible
in demos and posts.

**Independent Test**: Record a forced-conflict and a forced-recovery scenario and confirm the display
shows each arm's reaction state and the incident, and the follow-the-action camera frames the event.

**Acceptance Scenarios**:

1. **Given** an arm yielding or recovering, **When** it happens, **Then** the sidebar shows that arm's
   state and the incident summary while it lasts.
2. **Given** a recording containing an incident, **When** it plays, **Then** the camera frames the
   event.

---

### User Story 5 - A blocked pick finds another way (Priority: P3)

When the usual grip on a tool is blocked — a wrench lying against the handoff pad edge or beside another
tool, so the open fingers would close into the obstacle — the arm tries other grips (further along the
handle, the wrist turned, a socket gripped at another angle), skips grips that already failed at the
tool's current position, and, when no grip is clear, nudges the tool into open space and tries again.

**Why this priority**: Operators saw several wrenches around the pad that no arm would pick; each retry
repeated the same blocked grip until the tool was set aside.

**Independent Test**: Place an obstacle where the default grip's finger lands beside a wrench and confirm
the wrench is still picked with another grip; mark a grip as failed and confirm the next pick uses a
different one; place a wrench where no grip is clear and confirm it is nudged clear and then picked.

**Acceptance Scenarios**:

1. **Given** the default grip is blocked, **When** the arm picks the tool, **Then** it uses the most
   natural clear alternative grip and the lift verifies.
2. **Given** a grip physically failed at the tool's current position, **When** the pick is retried,
   **Then** that grip is skipped until the tool moves.
3. **Given** no grip is clear, **When** the pick is attempted, **Then** the tool is nudged into open space
   (at most twice) and re-observed, or set aside and reported if it still cannot be picked.

---

### Edge Cases

- Both arms decide to yield to each other at once (livelock): priority breaks the tie
  deterministically so one proceeds.
- The back-out path of a recovery is itself blocked or would create a new contact.
- A recovery happens while an arm carries a tool, including during a handoff with a tool on the pad.
- A disturbed tool ends up where no arm can reach it, on the handoff pad, or in another holder.
- An emergency occurs while the viewer is paused, or the operator stops or resets the run.
- Repeated incidents at the same place (bounds prevent endless loops).
- A slow-down that never ends because the other arm is stationary in the way (escalates to replan or
  deadlock resolution rather than waiting forever).
- Clearance to the bench and wall beside low storage (a finger approaching the bench next to the
  lower peg row).
- Scene 001 behaves exactly as before; its single arm has no other arm to watch.

## Requirements *(mandatory)*

### Functional Requirements

**Awareness and prevention**

- **FR-001**: Each arm MUST publish its current and next intended motion (where it and any carried
  tool will be, and when) for the other arm to plan and check against.
- **FR-002**: A planned motion MUST be checked against the other arm's published intended motion,
  not only its motion in progress.
- **FR-003**: While moving, the system MUST continuously measure clearance between the two arms
  (including carried tools) and between each arm (including its carried tool) and the bench, wall,
  storage, and stored or resting tools.
- **FR-004**: Below a caution distance an arm MUST slow its progress along its already verified path;
  below a stop distance it MUST halt before contact. Slowing and halting MUST NOT change the path's
  geometry.
- **FR-005**: When both arms must slow for each other, a deterministic priority MUST decide which
  yields; the other proceeds. Priority MUST favor an arm carrying a tool and an arm completing a
  handoff or placement.
- **FR-006**: An arm halted for clearance beyond a bounded time MUST replan or pass the situation to
  deadlock resolution rather than wait indefinitely.
- **FR-007**: The exclusive pad area of feature 004 MAY remain only as a fallback; primary pad
  coordination MUST come from published intent and clearance monitoring.

**Emergency handling and recovery**

- **FR-008**: Every unintended contact detected during execution MUST freeze all motion and be
  recorded as an incident classified as arm–arm, arm–environment, carried tool against a tool or
  storage, or tool disturbed.
- **FR-009**: The recoverable classes are arm–arm contact, a carried tool bumping another tool, and a
  stored tool knocked out of its holder (handled by FR-012). A recoverable contact MUST trigger
  recovery: back the lower-priority arm out along its own recent verified path, re-observe the world,
  and replan remaining work. Robot contact with the bench, wall, or storage, and any contact deeper
  than the recovery depth limit, MUST end the run honestly. Predicted near-misses of every class
  are always handled first by FR-004 to FR-006.
- **FR-010**: Recovery MUST be bounded (a maximum number of attempts per incident and per run);
  exceeding a bound MUST end the run with both arms holding position and an honest report.
- **FR-011**: The system MUST detect a mutual wait (neither arm progressing while each waits on the
  other) within a bounded window and resolve it by priority.
- **FR-012**: A tool that loses verified storage during a run MUST be re-queued if an arm can pick it,
  or named in an honest failure if none can.
- **FR-013**: After any recovery, success MUST still require every catalog tool physically verified in
  its holder after settling; recovery never relaxes verification.
- **FR-020**: A failed job (a pick, placement, or staging that does not verify, no IK solution, or a
  path that stays blocked) MUST be treated as a blocker, not a run failure: only the affected arm
  stops its job and withdraws to a safe pose, a `task_failure` incident is recorded, the world is
  re-observed, and the work is retried while the other arm continues. Each tool is retried at most
  3 times, then set aside so the remaining cleanup still happens; more than 12 blockers in a run
  end it honestly. Tools set aside are named in the final outcome.

**Evidence and visibility**

- **FR-014**: Run reports MUST list every incident (class, time, arms, tools, predicted or detected,
  action taken, attempts, outcome) and every slow-down or yield episode (arm, cause, duration,
  outcome); a run with any incident MUST NOT be reported as incident-free.
- **FR-015**: A reliability sweep MUST run a declared seed set and summarize per-seed outcome, stored
  count, simultaneity, handoffs, run time, and incidents by class, with replay commands.
- **FR-016**: The viewer sidebar MUST show when an arm is slowing, yielding, halted for safety, or
  recovering, and the latest incident; the follow-the-action camera MUST favor incidents and
  recoveries.
- **FR-017**: Runs MUST remain deterministic for a given seed and execution mode, including every
  slow-down, yield, and recovery.
- **FR-018**: Scene 001's behavior, reports, and seeded physics MUST remain bit-identical.

**Governance**

- **FR-019**: The constitution MUST gain an amendment defining which contacts may be recovered from,
  the recovery bounds, and how recoveries are reported, reconciling recovery with principles 3 and 6
  (verify before committing success; success is physical storage, not a receipt).

- **FR-025**: A pick MUST consider alternative grips (along the tool, with the wrist turned, and flipped),
  pre-checked for reach and for finger clearance from anything but the tool and the bench, and use the
  most natural clear one.
- **FR-026**: A grip that physically fails MUST be remembered for that tool's position and heading and
  skipped on retries; the memory MUST clear once the tool moves (about 1 cm or 5°).
- **FR-027**: When no grip is clear, the arm MUST nudge the tool into open space along a checked path, with
  contact between its fingers and that tool intended only during the nudge, at most twice per tool, then
  set it aside; every grip rejection and nudge MUST appear in the run report.
### Key Entities *(include if feature involves data)*

- **Motion intent**: an arm's published current and next motion — which arm, where the arm and its
  carried tool will be over time, when, and its priority.
- **Clearance sample**: a measured distance between two bodies (arm, carried tool, environment) at a
  moment, with the resulting speed decision (full, slowed, halted).
- **Yield episode**: an interval during which an arm slowed or halted for clearance — arm, cause,
  start, end, outcome (resumed, replanned, escalated).
- **Incident**: an unintended or unavoidable event — class, time, arms, tools, predicted or detected,
  recovery attempts, outcome.
- **Sweep summary**: per-seed results and totals for a declared seed set, comparable between sweeps.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: Across a 20-seed reliability sweep, at least 90 % of seeds complete the full 37-tool
  cleanup with every tool verified after settling.
- **SC-002**: The median share of motion time with both arms moving at once is at least 50 % across the
  sweep (feature 004 reached 31–38 %).
- **SC-003**: Zero unreported contacts: every unintended contact in any sweep run appears in that run's
  report as an incident.
- **SC-004**: In forced-conflict scenarios, 100 % complete without unintended contact, with separation
  never below the stop distance.
- **SC-005**: In forced-emergency scenarios, every recoverable incident is recovered and the run
  completes verified; every non-recoverable incident ends in an honest failure within 10 seconds of
  simulated time of the incident.
- **SC-006**: The median simultaneous cleanup time is at most 70 % of the one-arm-at-a-time time for the
  same seeds.
- **SC-007**: Scene 001's seeded physics baseline remains bit-identical.
- **SC-008**: In a recorded forced-recovery scenario, a viewer can identify from the display alone which
  arm yielded or recovered and why.

## Assumptions

- Feature 004 is the baseline: two arms, the 37-tool catalog, the handoff pad, per-arm observation, run
  reports with motion intervals, handoffs, and simultaneity, the carried-tool strike check, and the
  follow-the-action camera.
- Default distances: caution 15 cm and stop 5 cm between arms (including carried tools); smaller
  environment distances near storage, where arms must work close to holders. Exact values are set in
  planning from measured clearances.
- Default recovery bounds: 2 attempts per incident and 5 per run without cleanup progress (the run count
  resets whenever more tools are stored than at the previous recovery); deadlock window 5 s of simulated
  time.
- Default recovery depth limit: a recoverable-class contact that penetrates more than 5 mm is treated
  as non-recoverable and ends the run honestly.
- Intended contacts are never incidents: a tool touching its own holder or pad spot during placement,
  fingers touching the gripped tool, and resting tools touching the bench.
- The sweep's default seed set is seeds 0–19 of the clear scatter profile; clutter is out of scope.
- Simulation remains the only physical truth; no sensing, hardware, or model providers are added.
- The 30 frames-per-second viewer target from feature 004 still applies during slow-downs and
  recoveries.
- Open feature-004 geometry defects (such as clearance beside the lower wall-peg row, where seed 7
  currently fails) are handled by this feature's environment clearance monitoring or by storage fixes
  recorded in its plan.
