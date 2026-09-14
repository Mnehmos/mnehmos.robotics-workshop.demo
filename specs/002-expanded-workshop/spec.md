# Feature Specification: Expanded multi-scene workshop

**Feature Branch**: `002-expanded-workshop`

**Created**: 2026-09-13

**Status**: Draft

**Input**: User description: "Add different storage types (wall mounted, slotted, etc.).
Expand the wrenches to full sets of US and metric as well as socket sets and storage.
Expand the work area; add arms to cover area we can't reach as we expand. Just for the
demo, have the arm swivel up from bottom storage into set position so it's out of the way
during work. Introduce overlapping clutter the arm has to sift through, working towards
the baseline of a simulated general clutter planner as the next demo. When we build a new
demo, keep the old one as a selectable scene through a navigable menu."

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Pick any demo from a launch menu (Priority: P1)

An operator launches the workshop and gets a navigable menu of the available demo scenes —
today "001 · Hardmount wrench rack" and "002 · Expanded workshop". Choosing an entry boots
that scene with its own seed, controls, and evidence reports. After a run ends or is
stopped, the operator returns to the menu to replay, change seed, or switch scenes. The
v0.1 wrench-rack demo remains selectable and behaves exactly as its original spec requires.

**Why this priority**: The menu is the compatibility spine. Every future demo ships through
it, and it guarantees the old demo is never lost when a new one is built.

**Independent Test**: Launch, navigate the menu, select 001, and complete a seeded cleanup
that still satisfies the 001 acceptance criteria; then select 002 and confirm the expanded
scene loads. Delivers value on its own: two working demos, one launcher.

**Acceptance Scenarios**:

1. **Given** the launch menu, **When** the operator moves through the list and confirms an
   entry, **Then** the selected demo starts with its own seed, controls, and report
   destination.
2. **Given** a completed or stopped run, **When** the operator chooses to exit to the menu,
   **Then** the active run is cancelled safely with its evidence preserved, and every
   shipped demo is offered again.
3. **Given** scene 001 selected from the menu, **When** a seeded cleanup runs, **Then** all
   six wrenches verify stored per the 001 acceptance criteria and the report remains
   semantically unchanged (scene identity added).
4. **Given** the operator has toggled recording on, **When** a run starts, **Then**
   capture begins at run start and the finished video is written when the run ends
   (complete, failed, or cancelled), without altering physics or run outcome.

---

### User Story 2 - Full tool catalog in varied storage (Priority: P2)

An operator starts scene 002: a larger bench with a far zone, a back wall, and at least
three storage types — slotted bench holders, wall-mounted holders, and socket rails.
Complete metric and SAE/imperial combination-wrench sets plus metric and SAE socket
sets are scattered across both work zones. The second arm is mounted at its pedestal in
the working position from the start of this story, and the cleanup returns every tool
to its assigned holder via the arm that owns its zone, with placement verification
appropriate to each storage type (a wall wrench hangs supported on its peg; a socket
sits seated on its rail post; a slotted wrench rests in its slot). The stow/deploy
swivel choreography arrives in story 3.

**Why this priority**: This is the core observable capability of the new scene — many
more tools, clearly distinct storage, both zones served. Delivering it with the fixed
arm alone is physically impossible (the full catalog plus storage does not pack into
one arm's verified reach), so the second arm mounts from the start and story 3 adds the
deploy/stow choreography rather than the arm itself.

**Independent Test**: Seeded run of scene 002 with the full catalog scattered across
both zones; every wrench and socket is physically verified in its assigned holder
after settling, each placed by its zone-owning arm.

**Acceptance Scenarios**:

1. **Given** the seeded scatter of the full catalog, **When** the cleanup completes,
   **Then** every tool is physically verified in its assigned holder — position,
   orientation, and support contact per its storage type — and remains stored after a
   settling interval.
2. **Given** a wall-mounted wrench, **When** placed, **Then** it rests supported by its
   peg/hook in the assigned orientation, not merely near the wall.
3. **Given** a socket, **When** placed, **Then** it is seated on its assigned rail post
   with supporting contact.
4. **Given** a proposal to place a tool into the wrong holder or wrong storage type
   (including visually similar sizes across measurement systems), **When** validated,
   **Then** it is rejected.

---

### User Story 3 - Expanded work area with a deployable second arm (Priority: P3)

The work area grows beyond the fixed arm's reach. A second arm on a hinged mount starts
each run stowed below the work surface — out of the way, clear of all work. When the run
starts, it swivels up into its working position through a physically simulated, verified
motion, then serves the zones the first arm cannot reach (the expanded bench end and far
storage). The two arms never collide and never fight over the shared overlap zone.

**Why this priority**: Reach expansion is what makes the larger area usable, and the
stow/deploy swivel is explicitly requested demo behavior. It builds on the menu and the
expanded scene without being required by them.

**Independent Test**: Seeded run containing far-zone tools; the arm deploys at start,
completes every far-zone pick and placement, and records zero unintended contacts
involving either arm across the whole run.

**Acceptance Scenarios**:

1. **Given** run start with the second arm stowed, **When** deployment begins, **Then** it
   pivots up through a collision-checked motion to the working position and is verified
   stationary there before receiving any task.
2. **Given** the second arm stowed and the first arm working, **When** the first arm
   operates, **Then** the stowed arm records zero contact with tools, storage, the work
   surface, or the first arm.
3. **Given** far-zone tools, **When** the cleanup runs, **Then** every far-zone tool is
   completed by the second arm, and allocation never assigns a tool to an arm whose
   verified workspace does not contain both its pick and place locations.
4. **Given** both arms active with motions that would overlap in time, **When** the
   overlap-zone conflict exists, **Then** the system serializes them and records zero
   inter-arm contact. *(Superseded 2026-09-13 by spec 004: both arms move
   simultaneously; conflicts are prevented by synchronized preflight and a shared-zone
   lease.)*

---

### User Story 4 - Sift through overlapping clutter (Priority: P4)

The operator enables clutter scatter: tools are seeded with bounded, declared overlaps —
some resting on or against neighbors. The planner sifts: it re-observes after every
action, only attempts physically accessible grasps, and moves blocking tools out of the
way (to free space or their homes) before grasping a blocked target. When a pile defeats
it, the run stops with an honest failure and the seed is preserved as a regression case.

**Why this priority**: Clutter is the stated runway toward the general clutter planner,
which is the *next* demo. This story delivers the bounded baseline on top of the full
catalog and both arms; it is deliberately not a general clutter planner.

**Independent Test**: Run clutter mode across several seeds of the declared overlap
distribution; the run either verifies full storage or fails honestly, with zero
false-success claims and every failing seed replayable as a regression case.

**Acceptance Scenarios**:

1. **Given** a seeded overlapping scatter within the declared distribution, **When** the
   cleanup runs, **Then** the planner re-observes after every action and only attempts
   grasps on currently accessible tools.
2. **Given** a target blocked by another tool, **When** the target's turn comes,
   **Then** the blocker is relocated first and the target is grasped only afterward.
3. **Given** a pile the planner cannot resolve, **When** progress stalls or a motion
   fails, **Then** the run stops with an honest failure report and the seed is retained.
4. **Given** a completed clutter cleanup, **Then** every tool verifies stored exactly as
   in stories 2 and 3.

---

### Edge Cases

- Menu navigation with invalid or no input — the menu always offers at least all shipped
  scenes and rejects invalid selections safely.
- Switching scenes mid-run — the active run stops, its evidence is preserved, then the new
  scene boots fresh.
- A holder occupied by the wrong tool at place time — the placement is rejected and the
  planner removes the intruder first.
- Near-identical sizes across systems (e.g., a 13 mm and a 1/2 in wrench) — tools are
  identified by declared identity and size; look-alike placements must fail verification.
- Deploy interrupted by pause/stop — the animation pauses with the world; an aborted run
  leaves the arm verified where it is or safely stowed, never merely claimed deployed.
- A seed producing a wedged or ungraspable configuration — honest failure, seed preserved.
- A stored tool knocked off its wall peg or rail by another action — it is re-observed as
  misplaced and re-stored; the final verifier requires everything stored simultaneously.
- Both arms targeting the shared overlap zone at once — serialized by the allocator.
  *(Superseded by spec 004: an exclusive shared-zone lease admits one arm at a time;
  motion elsewhere is simultaneous.)*
- Clutter piles denser than the declared distribution — out of scope; the run reports the
  configuration as unsupported rather than pretending to plan it.

## Requirements *(mandatory)*

### Functional Requirements

**Scenes and menu**

- **FR-001**: The system MUST present, at launch, a navigable menu of every shipped demo
  scene, each with a name and short description, operable interactively and selectable
  non-interactively by scene identity.
- **FR-002**: Every run report MUST record its scene identity alongside the existing seed,
  receipts, and outcome, and scene identity MUST survive in preserved history.
- **FR-003**: The v0.1 wrench-rack scene MUST remain selectable and MUST continue to
  satisfy its original acceptance criteria without modification.
- **FR-004**: The operator MUST be able to exit any scene to the menu after stop or
  completion; switching scenes MUST cancel the active run safely and preserve its
  evidence.

**Storage variety and tool catalog**

- **FR-005**: The expanded scene MUST provide at least three distinct storage types —
  slotted bench holders, wall-mounted holders, and socket rail cells — each declaring the
  tool kind and size it accepts, with per-type placement verification (position,
  orientation, and supporting contact).
- **FR-006**: The scene MUST ship a declared, versioned tool catalog containing complete
  common metric and SAE/imperial combination-wrench sets and metric and SAE socket sets;
  every tool MUST carry a unique identity and an assigned home holder.
- **FR-007**: Placement verification MUST reject a tool resting in the wrong holder or the
  wrong storage type, including visually similar sizes across measurement systems.
- **FR-008**: Scattering MUST remain seeded and reproducible — the same seed reproduces
  initial conditions; different seeds vary positions, orientations, and (in clutter mode)
  pile layout. These are physical initial conditions, not prerecorded arrangements.

**Arms and deployment**

- **FR-009**: The work area MUST expand beyond the fixed arm's verified reach, and every
  unreachable zone MUST be served by an additional arm whose mount, workspace, and limits
  are declared and verified.
- **FR-010**: The second arm MUST begin each run stowed below the work surface, clear of
  all work; it MUST deploy by a physically simulated swivel into its working position when
  the run starts (or on operator command), and its arrival MUST be physically verified
  (stationary, no unintended contact) before it accepts tasks.
- **FR-011**: Deploy and stow MUST be semantic actions: validated, collision-checked,
  receipted, and never equated with success without physical verification.
- **FR-012**: Task allocation MUST assign each tool only to an arm whose verified workspace
  contains both its pick and place locations, and MUST prevent concurrent motion in the
  shared overlap zone. *(Superseded by spec 004 FR-005, FR-010, FR-011: a tool may be
  picked by one arm and stored by the other through the handoff pad; motion outside
  the leased shared zone is simultaneous.)*
- **FR-013**: While stowed, the second arm MUST remain free of contact with tools,
  storage, the work surface, and the first arm's motions.

**Clutter baseline**

- **FR-014**: Clutter mode MUST seed tools with bounded overlaps within a declared
  distribution (e.g., at most N tools deep, resting on or against neighbors); arbitrary
  piles beyond that distribution MUST be reported as unsupported, not planned.
- **FR-015**: The planner MUST re-observe after every action, MUST only attempt grasps on
  currently accessible tools, and MUST relocate blocking tools before grasping a blocked
  target.
- **FR-016**: Any physically failed or unresolvable situation MUST stop the run with an
  honest failure report, and failed seeds MUST be preserved as replayable regression
  cases.

**Governance and honesty**

- **FR-017**: All existing guards — action validation, workspace checks, joint-limit
  motion with collision sampling, bilateral grasp evidence, placement verification, and
  settling — MUST apply unchanged in meaning to the new scene, all storage types, both
  arms, and clutter mode.
- **FR-018**: The constitution's bounded-scope principle MUST be amended before
  implementation to permit the larger catalog, expanded area, and second arm, describing
  the concrete behavior change, affected verification, and compatibility consequences; the
  architecture card, README, and the engineering contract's observable capability MUST be
  updated to match what ships.
- **FR-019**: Scene reset and explicit scratch-data boundaries MUST remain the only
  live-world pose-writing points; no live pose writes during pick, place, deploy, or stow.
- **FR-020**: The interactive viewer MUST offer a record toggle: when armed, the next run
   is captured from run start to run end and exported as a video next to the run report;
   recording MUST be presentation-only (same executor, no physics or outcome influence)
   and MUST decline gracefully when video extras are unavailable.

### Key Entities *(include if feature involves data)*

- **Demo scene**: The selectable unit — identity, description, tool catalog, storage
  units, arms, seed policy, and the observable capability it demonstrates.
- **Tool**: Kind (metric/SAE wrench, metric/SAE socket), size, unique identity, assigned
  home holder.
- **Storage unit**: Type (slotted bench holder, wall-mounted holder, socket rail cell),
  location, accepted kind and size, occupancy state.
- **Arm**: Identity, mount (fixed or hinged-deployable), verified workspace, and state
  (stowed, deploying, working, stowing).
- **Clutter profile**: The declared overlap distribution used to seed piles.
- **Run evidence**: Scene identity, seed, action receipts (including deploy/stow), grasp
  and placement verification, and the honest outcome.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: An operator can start any listed demo from the launch menu in under 10
  seconds; every shipped demo appears and boots.
- **SC-002**: The v0.1 scene, selected through the menu, still passes its original
  acceptance criteria and the repository's full verification gates without modification.
- **SC-003**: In the expanded scene, seeded cleanups verify 100% of the declared catalog
  in correct holders after settling, on at least 5 consecutive default seeds
  non-interactively.
- **SC-004**: A single completed run exercises and verifies at least three storage types
  (bench slot, wall mount, rail cell).
- **SC-005**: In seeded runs containing far-zone tools, 100% of those tools are completed
  by the second arm, with zero unintended arm-to-arm or stowed-arm contacts across the
  run.
- **SC-006**: The swivel-up deploy occurs once per run from stowed, reaches the working
  position with verified arrival and no drift, and the stowed arm accumulates zero
  work-surface contacts before deployment.
- **SC-007**: In clutter mode, across at least 5 seeds of the declared overlap
  distribution, every run either verifies full storage or stops with an honest failure;
  the false-success rate is zero, and every failing seed replays as a regression case.
- **SC-008**: All existing repository verification gates pass, unchanged in meaning, with
  the new scene and menu present.
- **SC-009**: With recording toggled on, a run produces a playable video file spanning
  run start to run end, and the same seed produces the identical physical outcome with
  recording on or off.

## Assumptions

- Default declared catalog (adjustable at planning without changing the spec's intent):
  metric wrenches 8–19 mm (12), SAE wrenches 1/4–3/4 in (9), metric sockets
  {8, 10, 11, 13, 14, 17} mm (6), SAE sockets {1/4, 5/16, 3/8, 7/16, 1/2, 9/16} in (6) —
  33 tools total. Metric wrenches live on wall-mounted holders, SAE wrenches in slotted
  bench holders, sockets on two rail trays.
- All sockets share one declared drive size; drive size is not part of tool identity.
- Wall storage sits on the back wall within verified reach of at least one arm.
- The second arm is the same arm model as the first (no new third-party robot assets),
  on a hinged pedestal under the bench at the expanded end; "swivel up" is a pitch
  rotation about that hinge to a vertical working position. The hinge mount is part of
  the scene from story 2 (held in the working position); story 3 adds starting stowed
  below the bench plus the deploy/stow choreography and guards.
- Deployment happens automatically at run start; stow happens at run end or abort.
  Mid-run idle stowing is optional flavor, not a requirement.
- Clutter mode is an operator-selectable scatter profile of scene 002 (also selectable
  non-interactively), seeded like all other scattering.
- The menu uses the native interactive viewer's existing input style; non-interactive runs
  select scenes by identity. 
- Non-goals (future specs, not this one): a general clutter planner for arbitrary piles, a
  model provider, sensing or pose uncertainty, ROS, real hardware, mobile platforms, more
  than two arms, and calibrated metallurgy. Scene 001's artifacts may be regenerated by
  the composer, but its observable behavior and report semantics do not change.
