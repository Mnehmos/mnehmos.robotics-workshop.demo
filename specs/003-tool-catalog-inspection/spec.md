# Feature Specification: Tool catalog expansion and inspection booth

**Feature Branch**: `003-tool-catalog-inspection`

**Created**: 2026-09-13

**Status**: Draft

**Input**: User description: "Model a bunch of tools, different shapes and sizes — from
wrenches, to levels, to pry bars — plus the RFID emulator. Expand that catalog. Ensure
there is a viewer like a photobooth for inspection of tools individually, where we can
pick them up and rotate them with the mouse."

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Inspect any tool alone in a photobooth viewer (Priority: P1)

An operator opens the inspection booth and sees one tool at a time, centered under
studio lighting on a neutral turntable. Dragging the mouse rotates the tool (orbit);
the scroll wheel zooms. Left/Right cycles through the whole declared catalog; a caption
panel shows the tool's identity (id, kind, size label, emulated tag id, dimensions,
home holder, owning scene and storage type). `R` re-drops the tool so it settles
naturally on the turntable floor.

**Why this priority**: Inspection is independent of every in-scene workflow — it works
today, needs no storage or planning, and is the fastest way to review every tool's
geometry as the catalog grows.

**Independent Test**: Launch the booth, cycle through all catalog tools with
Left/Right, drag-rotate and zoom each; every tool renders its expected shape and its
caption matches the catalog entry.

**Acceptance Scenarios**:

1. **Given** the booth at launch, **When** it opens, **Then** the first catalog tool is
   shown centered and stable on the floor with its caption panel filled from the
   catalog.
2. **Given** any tool on the turntable, **When** the operator drags the mouse, **Then**
   the view orbits around the tool; scrolling zooms in/out within sane limits.
3. **Given** the booth, **When** the operator presses Left/Right, **Then** the previous
   or next catalog tool loads in the same scene (no restart) with its caption updated.
4. **Given** a tool on the floor, **When** the operator presses `R`, **Then** the tool
   re-drops from a raised pose and settles physically (no teleported final pose).

---

### User Story 2 - New tool shapes live in the workshop catalog (Priority: P2)

The declared catalog grows beyond wrenches and sockets: torpedo levels (two sizes) and
pry bars (two sizes) join the tool set, each modeled with distinct geometry (levels:
elongated body, vial windows, hanging hole; pry bars: long flat stock with a bent claw
end), and each hangs on its own wall peg like the wrench field. Every tool in every
scene carries an emulated tag identity surfaced at the observation boundary (no
physical sensing).

**Why this priority**: These are the user-facing "different shapes and sizes". They use
existing storage machinery (wall pegs), so they land without new verification kinds,
but they are only safe to add after inspection exists to eyeball their geometry (P1).

**Independent Test**: The booth shows each new tool correctly; a scene-002 seeded run
can pick up a level and a pry bar from scatter and hang both on their pegs with the
wall-peg verification passing (or fails honestly with a preserved seed).

**Acceptance Scenarios**:

1. **Given** the expanded catalog, **When** the catalog validator runs, **Then** every
   tool has a unique id, one compatible home holder, and a hang offset consistent with
   its geometry.
2. **Given** a level or pry bar lying on the bench, **When** placed on its peg,
   **Then** it hangs flat against the wall (thickness parallel to the wall normal,
   long axis vertical) with peg support contact, verified after settling.
3. **Given** any tool, **When** observed, **Then** its emulated tag id is reported as
   declared metadata only — never as a sensing claim.

---

### Edge Cases

- A catalog entry with no emulated tag id still inspects and stores normally (tag id
  optional, shown as "—").
- Left/Right cycling wraps at both ends of the catalog.
- A tool whose geometry is taller than the booth floor pose settles without falling
  through or jittering at the turntable center.
- Adding tools must not change scene 001's six-wrench behavior or its acceptance
  criteria.
- Hanging a level whose hanging hole sits off-center must not be reported as stored
  when its length axis is not vertical (orientation predicate, not merely proximity).

## Requirements *(mandatory)*

### Functional Requirements

- **FR-001**: The system MUST provide an inspection viewer that presents exactly one
  tool at a time on a neutral floor, with orbit-by-drag and zoom-by-scroll camera
  control, usable without a robot, planner, or scene run.
- **FR-002**: The viewer MUST cycle through every registered tool of the selected
  scene's catalog (Left/Right, wrapping), reloading the scene between tools, and MUST
  display a caption with the tool's declared identity (id, kind, size label, emulated
  tag id, length, home holder, storage type).
- **FR-003**: The viewer MUST support re-dropping the current tool from a raised pose
  so its resting state comes from physics, and MUST exit cleanly with Esc.
- **FR-004**: The workshop catalog MUST gain torpedo levels (two sizes) and pry bars
  (two sizes) with distinct modeled geometry and declared hang points, stored on
  wall pegs; existing wrenches and sockets keep their ids and behavior.
- **FR-005**: Every catalog tool MUST carry an optional emulated tag identity as
  declared metadata, surfaced in observations and the inspection caption; the system
  MUST NOT claim physical sensing of tags.
- **FR-006**: Placement verification for the new wall-hung tools MUST reuse the
  wall-hang predicate (thickness axis parallel to the wall normal, long axis vertical,
  peg support contact, low speed) with each tool's declared dimensions, and MUST
  reject near-miss orientations.
- **FR-007**: Scene 001 MUST remain selectable and behaviorally unchanged; its
  six-wrench acceptance criteria and verification gates stay green.

### Key Entities

- **Tool (extended)**: as before, plus `hang_offset` (distance from tool center to its
  hanging hole along the long axis, 0 when not hangable) and `tag_id` (emulated
  identity, optional).
- **Inspection session**: the tool currently shown, its caption data, and the viewer
  state (tool index, camera).

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: Every registered tool of a scene can be loaded in the booth and cycled
  with Left/Right in under 2 seconds per tool on the development machine.
- **SC-002**: All repository verification gates pass with the expanded catalog, and
  scene 001's acceptance behavior is unchanged.
- **SC-003**: A seeded scene-002 run hangs at least one level and one pry bar with
  physical verification, or fails honestly with the seed preserved as a regression
  case.
- **SC-004**: The catalog grows by at least four new tools (two levels, two pry bars)
  with unique geometry, and the validator rejects duplicate ids, missing holders, or
  incompatible holder kinds.

## Assumptions

- New storage kinds are out of scope this round: levels and pry bars hang on wall pegs
  (same predicate as wrenches), tuning hole placement rather than adding machinery.
- The RFID emulator this round is identity metadata per tool plus caption display;
  modeled tag bodies, reading stations, or tag-gated actions are a later spec.
- Levels/pry bars spawn in the existing arm-1 scatter zones; suitcase/structured
  storage expansions stay in their own feature.
- Booth lighting/backdrop is presentation-only and never influences physics.
- The booth lives beside the existing demo entry point and requires the same extras
  (GLFW); headless machines cannot run it, which is acceptable for an inspection tool.
