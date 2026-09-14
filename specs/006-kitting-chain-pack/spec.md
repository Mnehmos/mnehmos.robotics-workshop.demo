# Feature Specification: Robotic kitting line for traceable chain-pack connector kits

**Feature Branch**: `006-kitting-chain-pack`

**Created**: 2026-09-14

**Status**: Draft

**Input**: User description: "Next scene: a robotic kitting line that builds a connected chain pack — one continuous clear film tube subdivided by transverse seals so every component of an electrical splice kit sits in its own sealed, labeled pocket. Recipe-driven (start with `#4 → #4 WITH GND`), two arms (one services component bins, one works the packaging side), a film that unwinds and indexes by each component's pitch, air expelled before each cross-seal, a label per pocket and a kit header, final inspection of expected versus observed BOM, and full traceability from every pocket back to the manufacturer part number and lot. Finish on a kit summary such as `KIT #00447 · 8 / 8 COMPONENTS VERIFIED · SEALS 9 / 9 PASS · TRACEABILITY COMPLETE · READY FOR FIELD`."

## Context

Electricians splicing feeders need a specific set of parts per splice: compression splices for each
phase and the ground, adhesive-lined heat shrink for each, and installation data. Today those parts
come from separate bulk bins. A chain pack — one strip of individually sealed, labeled pockets —
turns that set into an indexed consumable: the kit is visibly complete, each part stays sealed
until needed, and every pocket carries the records needed to trace it back to its source.

Commercial automatic baggers already build chain bags from poly tubing with robotic infeed and
print-and-apply labeling, so the line mirrors a real packaging architecture. For the workshop this
is the third demonstration: robotic manipulation, flexible recipe-driven manufacturing, packaging,
inspection, and traceability in one understandable scene.

Reference kit strip for recipe `KIT-4-4-GND` (`#4 → #4 WITH GND`), left to right:

`[MAIN CRIMP A] [MAIN CRIMP B] [MAIN CRIMP C] [GND CRIMP] [HS A] [HS B] [HS C] [HS GND] [INFO]`

## Clarifications

### Session 2026-09-14

- Q: How physically should the film tube, pockets, seals, and air expulsion be simulated? → A:
  As true flexible film. The tube unwinds and deforms under the parts, collapses around each part
  when air is expelled, and is pinched closed by the seal bar, so the simulated line matches what a
  sensor would see on the real line (real-world transfer and digital twinning).
- Q: What is "vision" in this scene: rendered camera images interpreted by the system, or
  verification from simulated ground truth presented as an inspection station? → A: Both.
  Inspection stations interpret rendered camera images (so the pipeline transfers to real
  hardware), and the simulation's true state is also available, because the line will run as a
  real-time digital twin whose state is reconstructed from real-world sensing by software.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - One recipe becomes one finished, verified chain pack (Priority: P1)

The operator selects recipe `KIT-4-4-GND` and starts the line. The film advances; for each bill-of-
materials line in order, the correct component is taken from its bin, loaded into the open pocket,
confirmed to be the right part fully inside the pocket, the pocket's air is expelled, the pocket is
cross-sealed, and a label naming the component is applied; then the film indexes to the next
pocket. After the last component, an information pocket and a kit header are produced, the strip is
terminated, the whole strip is inspected, and the finished kit is placed in the output tote. The
display ends on a kit summary with components verified, seals passed, and traceability complete.

**Why this priority**: This is the scene's capability. Everything else refines or explains it.

**Independent Test**: Run a seeded `KIT-4-4-GND` build and confirm the output tote holds one strip
with eight component pockets plus an information pocket, each pocket holding exactly its BOM
component, every seal passing, every label matching its pocket, and the summary reporting 8 / 8
components verified and 9 / 9 seals pass.

**Acceptance Scenarios**:

1. **Given** recipe `KIT-4-4-GND` and stocked bins, **When** the build runs, **Then** pockets are
   filled in BOM order, one component per pocket, each verified before its seal.
2. **Given** a loaded and verified pocket, **When** it is sealed, **Then** the component lies fully
   within the pocket (nothing trapped in the seal), air has been expelled so the film sits close
   around the component, and the seal is verified.
3. **Given** a sealed pocket, **When** it is labeled, **Then** the label carries the component
   description, quantity, manufacturer part number, and die or size data for that pocket.
4. **Given** the last BOM line is complete, **When** the kit terminates, **Then** an information
   pocket and a kit header (kit name, kit lot, link to installation and tooling data) are produced
   and the strip is separated from the roll.
5. **Given** a terminated strip, **When** final inspection runs, **Then** the observed sequence of
   components and labels equals the recipe's expected sequence before the kit is declared ready.

---

### User Story 2 - Every pocket traces back to its source (Priority: P2)

Each component bin is stocked from a received lot with manufacturer records. When a component is
packed, its pocket inherits those records; the finished kit carries the complete set plus its own
kit lot and pack date. Bin quantities decrease as parts are consumed. The operator can export a
kit record showing, for every pocket, what was packed, from which manufacturer lot, and whether it
passed each check.

**Why this priority**: Repackaging certified electrical components is only sellable if the chain of
records survives the repackaging. Traceability is what turns a packaging demo into a manufacturing
cell.

**Independent Test**: Build a kit and confirm its record lists, for every pocket, the manufacturer,
manufacturer part number, manufacturer lot, conductor range, die or tooling data, certification
metadata, and check results, and that bin quantities decreased by exactly what was packed.

**Acceptance Scenarios**:

1. **Given** bins stocked with lot records, **When** a kit is built, **Then** every pocket's record
   matches the bin its component came from.
2. **Given** a completed kit, **When** its record is exported, **Then** it includes kit SKU, kit lot,
   pack date, and each pocket's component and source records and check outcomes.
3. **Given** several kits built in sequence, **When** inventory is reconciled, **Then** received minus
   packed equals remaining for every bin.

---

### User Story 3 - Wrong, missing, or substituted parts never get sealed in (Priority: P3)

If a component cannot be verified as exactly the required one — wrong size of splice, ordinary
thin-wall heat shrink where adhesive-lined is required, a part lying partly in the seal zone, or an
empty bin — the line does not seal that pocket with it. It removes or corrects the part and retries
within bounds, or stops the kit honestly and says why. A kit is never reported ready unless every
pocket verified.

**Why this priority**: A kit with one wrong part is worse than no kit. Refusal behavior is what makes
the verification meaningful.

**Independent Test**: Run injected-fault builds (wrong-size splice in a bin, thin-wall heat shrink in
the adhesive-lined bin, an empty bin, a component left overlapping the seal zone) and confirm each
fault is caught before sealing, handled or reported, and never yields a kit reported ready.

**Acceptance Scenarios**:

1. **Given** a component that does not match its BOM line, **When** it is inspected in the pocket,
   **Then** the pocket is not sealed and the part is removed to a reject location.
2. **Given** heat shrink of the right diameter but without adhesive lining, **When** the line checks
   it against a BOM line requiring adhesive-lined heat shrink, **Then** it is refused.
3. **Given** a bin that runs out mid-kit, **When** the next component is required, **Then** the line
   stops that kit honestly, naming the missing part, and does not substitute.
4. **Given** a component partly in the seal zone, **When** the seal would close, **Then** the seal does
   not close on it; the part is repositioned and re-verified, or the kit stops honestly.

---

### User Story 4 - Pocket length follows the part, and recipes switch without retooling (Priority: P4)

Each pocket's length follows its component's required pitch: a short `#4` splice gets a short
pocket, a 2.36-inch reducing splice a longer one, a long piece of 3/4-inch heat shrink a longer one
still. Switching to a second recipe, `KIT-2/0-4-GND` (`2/0 → #4 WITH GND`, using reducing splices),
changes the strip automatically.

**Why this priority**: Variable pitch from one roll is the main advantage of tubing over premade bags
and shows flexible, recipe-driven manufacturing.

**Independent Test**: Build one kit of each recipe and confirm each pocket's length matches its
component's pitch within tolerance and the two strips differ only as their recipes require.

**Acceptance Scenarios**:

1. **Given** components of different lengths, **When** their pockets are formed, **Then** each pocket's
   length equals that component's pitch within tolerance.
2. **Given** the operator selects `KIT-2/0-4-GND`, **When** the build runs, **Then** the reducing
   splices are packed in longer pockets without any other reconfiguration.

---

### User Story 5 - The audience can follow the line (Priority: P5)

Watching the viewer or a recording, the audience sees each station act in turn — film advance, pick,
load, inspect, air expulsion, seal, label, index — and a live panel showing the recipe, current
pocket, components verified, seals passed, and traceability status, ending on the kit summary.

**Why this priority**: Presentation of stories 1–4; it makes the process legible in demos and posts.

**Independent Test**: Record a full `KIT-4-4-GND` build under one minute and confirm every station is
seen acting and the final frame shows the kit summary.

**Acceptance Scenarios**:

1. **Given** a running build, **When** a station acts, **Then** the display names the station and the
   pocket it is working on.
2. **Given** a completed kit, **When** the build ends, **Then** the display shows kit number, components
   verified, seals passed, traceability complete, and ready for field.

---

### Edge Cases

- A component arrives misoriented (a splice turned end-for-end, heat shrink rolled against a tray wall).
- Heat shrink pieces nest or cling together, so two are picked as one.
- The film fails to index the full pitch, or a pocket's opening does not accept the component.
- A seal fails verification (component or film fold in the seal zone).
- A label is misapplied, skewed, or unreadable at final inspection.
- A bin's lot changes partway through a kit (mixed lots must be recorded per pocket, not assumed).
- A component is longer than the longest pocket the line can form.
- Both arms need the loading station at once (the arm-awareness and recovery rules of feature 005
  apply).
- The operator stops or resets mid-kit: a partial strip is never reported as a finished kit.
- Scenes 001 and 002 behave exactly as before.

## Requirements *(mandatory)*

### Functional Requirements

**Recipe and inventory**

- **FR-001**: The line MUST build kits from a selected recipe whose BOM lists, in pocket order, each
  component's type, construction, size or conductor range, cut length where applicable, and quantity.
- **FR-002**: The scene MUST offer at least recipes `KIT-4-4-GND` and `KIT-2/0-4-GND`.
- **FR-003**: Each component bin MUST hold a stocked lot record: manufacturer, manufacturer part number,
  manufacturer lot, conductor range, die or tooling data, certification metadata, received quantity, and
  remaining quantity.
- **FR-004**: The line MUST refuse to substitute a component that does not match its BOM line in every
  listed attribute (for example, thin-wall heat shrink for adhesive-lined of the same diameter).
- **FR-005**: Remaining bin quantities MUST decrease by exactly the components packed.

**Film and pockets**

- **FR-006**: The film MUST advance by each pocket's required pitch, derived from its component, so
  pocket lengths vary within one strip.
- **FR-007**: Each pocket MUST receive exactly one BOM line's components before it is sealed.
- **FR-008**: Before sealing, the line MUST verify the component's identity and that it lies fully
  within the pocket and clear of the seal zone. Verification MUST come from interpreting rendered
  images from the station's camera, and MUST be cross-checked against the simulation's true state;
  a disagreement between the two MUST block the seal and be reported.
- **FR-009**: Before sealing, the line MUST expel air so the film closes around the component.
- **FR-010**: Every transverse seal MUST be verified; a failed seal MUST prevent the kit from being
  reported ready.
- **FR-011**: Each sealed pocket MUST receive a label with component description, quantity, manufacturer
  part number, and die or size data; the kit MUST receive a header with kit name, kit lot, pack date,
  and a code linking installation and tooling data.
- **FR-012**: After the last BOM line, the line MUST produce an information pocket, terminate the strip,
  and move the finished kit to the output tote.
- **FR-023**: The film MUST be simulated as a physically deformable material: it unwinds under tension,
  drapes and deforms around loaded parts, collapses onto each part when air is expelled, is held closed
  where the seal bar pinches it, and carries labels that move with it. Checks of fit, collapse, and seal
  MUST be measured from the simulated film, not assumed from station state.
- **FR-024**: The film simulation MUST stay numerically stable (no explosions, tunnelling of parts through
  film, or runaway motion) for a complete kit; an instability MUST stop the kit honestly as a failure.

**Inspection, faults, and records**

- **FR-013**: Final inspection MUST compare the observed pocket sequence (components and labels), read from
  rendered camera images, with the recipe's expected sequence and with the simulation's true state; only an
  exact three-way match with all checks passed may be reported ready for field.
- **FR-022**: Every inspection MUST record both its image-derived result and the true-state result, so the
  image pipeline's accuracy can be measured and the same pipeline can later drive a real line whose twin
  state is reconstructed from its sensors.
- **FR-014**: A component that fails verification MUST be removed to a reject location and the pocket
  retried within bounds; an empty bin or exhausted retries MUST stop the kit honestly, naming the cause.
- **FR-015**: Every completed kit MUST produce an exportable kit record: kit SKU, kit lot, pack date, and
  for every pocket its component, source bin records, pitch, and the outcome of each check.
- **FR-016**: Runs MUST be seeded and deterministic, including component presentation and fault injection.
- **FR-017**: Both arms MUST operate under the awareness, yielding, and bounded recovery behavior of
  feature 005; station conflicts MUST NOT stop a kit that can safely continue.

**Presentation and compatibility**

- **FR-018**: The viewer MUST show the active station, current pocket, components verified, seals passed,
  and traceability status, and end on the kit summary; recordings MUST use the follow-the-action camera.
- **FR-019**: The scene MUST be selectable from the scene menu and the command line like scenes 001 and 002.
- **FR-020**: Scenes 001 and 002 MUST remain unchanged; scene 001's seeded physics MUST stay bit-identical.
- **FR-021**: The constitution MUST gain an amendment declaring scene 003's bounds (stations, arms, film,
  bins, recipes) and any sensing the scene uses.

### Key Entities *(include if feature involves data)*

- **Recipe (kit SKU)**: name, ordered BOM lines, information-pocket content, header content.
- **BOM line**: component type, construction, size or conductor range, cut length, quantity, required pitch.
- **Component bin**: component type, stocked lot record (manufacturer, part number, lot, conductor range,
  die or tooling data, certification metadata), received and remaining quantity.
- **Pocket**: position in the strip, pitch, the BOM line and bin it was filled from, check outcomes (identity,
  fit, air expulsion, seal, label).
- **Kit**: kit number, recipe, kit lot, pack date, ordered pockets, header, final inspection result, status.
- **Kit record**: the exported traceability document for one kit.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: Across a 20-seed sweep of `KIT-4-4-GND`, at least 90 % of builds finish with 8 / 8 components
  verified, 9 / 9 seals passing, every label matching its pocket, and the kit in the output tote.
- **SC-002**: Every kit reported ready has an observed pocket sequence identical to its recipe; zero kits are
  reported ready with any failed check.
- **SC-009**: Image-based inspection agrees with the simulation's true state on at least 99 % of pocket
  identity, fit, and label checks across the sweep, and every disagreement is reported rather than resolved
  silently.
- **SC-003**: 100 % of injected wrong-part, wrong-construction, seal-zone, and empty-bin faults are caught before
  a seal closes on the fault.
- **SC-004**: For every completed kit, 100 % of pockets trace to a bin's manufacturer, part number, and lot, and
  inventory reconciles exactly (received − packed = remaining).
- **SC-005**: For both recipes, every pocket's length matches its component's pitch within 5 mm.
- **SC-006**: A `KIT-4-4-GND` build completes in under 6 simulated minutes.
- **SC-007**: A recording of a full build plays in under 1 minute and shows every station acting and the
  final kit summary.
- **SC-008**: Scenes 001 and 002 behave unchanged; scene 001's seeded physics baseline stays bit-identical.
- **SC-010**: Across the sweep, zero builds end in film instability, and no part ever passes through the
  film.
- **SC-011**: The live viewer shows the line at no less than half real-time speed while rendering at 30 frames
  per second, so the build can be watched and twinned live.

## Assumptions

- **MVP line**: one straight line about 1.8 m (6 ft) long with the two arms of the existing architecture:
  arm A services the component bins and reject location; arm B works the packaging side (loading, and
  moving the finished kit to the tote). Film, air expulsion, seal bar, and label head are line stations.
- **Film**: one 6-inch clear roll runs horizontally through the middle of the cell. The modeled material is
  the prototype choice — 4-mil clear LDPE tubing with air expelled before sealing, not a true long-duration
  vacuum package (that would need PA/PE coextruded film and is out of scope).
- **Components**: compression splices are presented rigidly and oriented in bins or step feeders; heat shrink
  is pre-cut and presented in gravity magazines or trays (cutting from bulk tubing is out of scope).
- **Reference parts**: the Penn-Union `BCUR-2/0-4` reducing splice (2/0 AWG to #4 AWG, 2.36 in overall) is
  modeled from its published data; other part numbers, lots, and label contents are illustrative placeholders
  until confirmed against the actual BOM.
- **BOM for `KIT-4-4-GND`**: three phase splices, one ground splice, four adhesive-lined heat shrink pieces (one
  per splice), and one information pocket — nine pockets and nine seals.
- **Labels**: adhesive labels are applied per pocket and as a kit header; printing directly on the film is out
  of scope.
- **Compliance**: the scene records certification metadata and preserves it through repackaging (in the spirit
  of UL's Repackaged Products Program); it does not claim or model certification.
- **Perforation and tear-off**: represented as a marked separation between pockets, not simulated tearing.
- **Flexible film risk**: deformable film is the largest technical risk (stability, contact with small
  parts, and speed). Planning must prove a single-pocket film prototype (load, collapse, seal) before the
  full line is built.
- **Constitution**: the scene-003 amendment declares the line's bounds and simulated cameras whose rendered
  images are interpreted by the software, alongside true-state checks (principle 7's "no sensing" bound).
- **Reuse**: the arm awareness, yielding, blocker retry, and follow-the-action camera from features 004–005 are
  reused, not rebuilt.
