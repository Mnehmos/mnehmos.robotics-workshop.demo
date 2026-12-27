# FAB 02 • machine tooling

[MP4](Fab-02.mp4) · [Attention telemetry](tools-attention.json) · [Uniform telemetry](tools-baseline.json)

![Four robots trimming plate, fitting the skid, welding and driving bolts](Fab-02.gif)

A four-arm cell builds a small skid on two fixed rails. The rear member is
280 × 40 × 8 mm flat stock. The removable front member carries two captive
fasteners. Only the handling arm uses parallel fingers. The powered wrists have
their own flange-mounted collision geometry. Internal Panda finger coordinates
remain for compatibility, with their finger geometry removed. All three heads
are custom simulation designs inspired by commercial tool families.

## Tool choices

- **Straight plasma torch.** The clamp, segmented barrel, retaining cap,
  shield and small nozzle follow the component layout of a
  [Hypertherm Duramax mini machine torch](https://www.hypertherm.com/resources/resources-by-product/?productCode=POWERMAX65).
  The simulated torch trims 60 mm off each end of a 400 mm blank. The flat
  plate has a modeled density of 7,850 kg/m³ and a final mass of about 0.703 kg.
  During a pass, the controller checks the height of the tip above the
  horizontal top plane every 4 ms. The arm lifts before the model releases
  the end piece at the predefined cut interface.
- **MIG torch.** A modular bent neck, gas nozzle, contact tip and wire follow
  the form of [ABICOR BINZEL robotic MIG guns](https://www.binzel-abicor.com/uploads/Content/USA/PDF-Files/PDF_Files_ROBO/Catalogs/LIT.9075_Robo_Catalog_10-20_Web.pdf).
  The wire points into each joint at 45° in the transverse plane. A separate
  rotary axis turns the neck 180° above the work for the far side. A deviation
  of more than 2° aborts the pass. The two 44 mm passes on each edge use
  continuous joint interpolation through intermediate waypoints.
- **Powered socket.** [Atlas Copco fixtured nutrunners](https://www.atlascopco.com/content/dam/atlas-copco/industrial-technique/products/fixtured-applications/general-documents/W_Fixturedapplications.pdf)
  motivated the spindle and angle feedback. A [metric hex head drawing](https://www.aspenfasteners.com/content/2D_PDF/product80/ME174-12175X18.PDF)
  provided the M12 × 1.75 pitch and 19 mm hex reference. The shank length and
  fixture are specific to this skid. The modeled socket has six separate
  flats with a 20.3 mm opening for numerical clearance. The spindle rotates
  to the nearest matching hex orientation before descending. Only the spindle
  receives drive torque. Contacts transmit it to the bolt head. The simulated
  helical joint advances 1.75 mm per turn, with 16 mm travel to the seat.
  The robot follows actual measured feed, then retracts before moving sideways.

## Results

| Measurement | Frozen attention | Programmed |
|---|---:|---:|
| Simulated time | 100.584 s | 100.492 s |
| Completed cuts / seams / bolts | 2 / 4 / 2 | 2 / 4 / 2 |
| Active process samples | 4,950 | 4,950 |
| Greatest distance to commanded segment | 0.167 mm | 0.163 mm |
| Plasma gap range | 2.976–3.194 mm | 2.990–3.190 mm |
| Final turns per bolt, rounded | 9.14 | 9.14 |
| Uniform fallback calls | 0 | 0 |

Distance to a segment measures lateral and endpoint error. It does not measure
timing lag. The JSON field `max_sample_error_m` separately reports distance to
the nominal waypoint at the sample instant. The field `contact_samples` counts
individual socket/bolt contact pairs across checks. Multiple pairs can exist
at one instant. Clearance is measured relative to the nominal horizontal
surface, including the short lead-in and lead-out beyond the edge.

## What failed during development

The rotary mount first inherited the Panda wrist travel limit, preventing a
half-turn. Giving it its own rotary joint solved the problem. The next run
turned the first bolt but lost alignment at the second, which led to the
hex alignment step. The passing negative-control test moves each socket flat 4 mm
outward. The spindle turned more than 50 radians while the bolt turned less than 0.05 radians. The controller stopped without crediting a bolt.

## Scope

MuJoCo integrates the moving parts, friction grasp, drops and socket contacts.
The thermal processes remain simplified. Interface release models separation,
and point constraints model welded connections to a fixed fixture. The model
uses a helical constraint, a travel stop, a spin lock and a final connection
to represent a seated bolt. No thread flanks, clamp preload or specified
tightening torque are validated. The 10 N, 80 ms upward check tests connection
bookkeeping against a disconnected copy. It gives no load rating.

Visual cable curves, sparks, bead deposits, table holes and tube end shading
are illustrative. Power head inertia and collision shapes are approximate.
The simulation assumes known part poses and fixed tooling. Process selection,
waypoints and checks are programmed. Frozen attention changes the inverse
kinematics weighting. Both trials used the same skid. No hardware, process
qualification or generalization to other jobs is claimed.

Run the [README commands](../README.md) and add `--controller baseline` to
the simulation command to reproduce the second column of measurements.
