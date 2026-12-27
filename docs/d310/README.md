# D310 • fixed-wheel parts-bin dolly

[Watch the line](../D310.mp4) · [STEP assembly](D310.step) · [FreeCAD solids](D310.FCStd) · [Bill of materials](D310-bom.csv)

![Indexed production replay and roll inspection](../D310.gif)

The D310 carries a lift-out bin straight along a level aisle. It has four
fixed wheels, a welded rear stop and a removable front stop. It does not
steer. The bin rests on two rails, with 6 mm of nominal longitudinal
clearance per end between its 118 mm footprint and the stops. The stops
locate the bin in one axis. Lateral retention relies on friction.

The concept assembly is 280 × 310 × 222 mm with the bin. The wheels are
64 mm in diameter. The STEP export was reloaded as 29 valid solids. The
generator also checks every bounding-box candidate for common volume
over 0.001 mm³. This checks nominal solid interference only. Running
clearances under load, axle retention, thread geometry, fastener captivity,
weld preparation and production tolerances require engineering before
manufacture. The 3 kg test load includes the bin and is not a payload rating.

## Stations

| Station | Resources and work | Mean occupied time, attention |
|---|---|---:|
| 01 | Plasma head trims a 400 mm blank. Gripper fits the rear plate to two preassembled wheel rails. | 26.12 s |
| 02 | Indexable MIG-style torch makes four passes across the two rear joints. | 37.60 s |
| 03 | Second gripper fits the front stop. Six-point spindle seats two captive M12 fasteners. Includes assembly checks. | 34.24 s |
| 04 | Load the bin, test straight rolling, classify and clear the unit. | 8.00 s assumed, including 2.00 s of physics |

Each 1.6 m transfer takes 4.6 s including settling. A feedback-controlled
slide carries the workpiece and fixture through three transfers. The rear
plate rides unsecured on the rails during the first transfer. The model
checks its seating again at the next stop. The cutter and fit-up bench,
MIG bench and fastening bench occupy separate places in a shared world.
The five robot arms use the [FAB 02 tooling](../tooling.md). Each simulated
build starts with its own staged parts, preassembled wheel rails and clean
work area. Wheel production, staging, offcut removal, bin loading and
pallet return are outside the detailed motion model.

The line uses a synchronous, zero-buffer schedule. Each cycle ends when
the slowest occupied station finishes, then carriers index together. The
three workstations follow measured simulated operation windows sampled
at 25 Hz. At inspection, six seconds of handling time are assumed. The
video aligns different units' recorded motion on that schedule and follows
unit 04. It cuts between operations and then shows units 03 and 04 at
normal speed. Multiple carriers were not integrated in a common contact
solve. Inter-carrier collisions and replenishment delays remain untested.

## What passed

[Attention batch](../lot-attention.json) · [Uniform batch](../lot-baseline.json)

| Six-unit lot | Frozen attention | Programmed |
|---|---:|---:|
| Completed assemblies | 6 | 6 |
| Accepted / rejected | 5 / 1 | 5 / 1 |
| Fill through final inspection | 330.76 s | 330.72 s |
| Full-line index interval | 42.20 s | 42.20 s |
| Ideal gross rate at steady state | 85.3/h | 85.3/h |

The six staged offsets in mm are 0, +0.25, −0.25, +0.40, −0.40 and +0.10.
The rear stock and front stop use opposite signed offsets along the local y
axis. Every build undergoes a joint-retention check and three position
checks. The attention weights are frozen. The sequence, process gates and
scheduling are programmed. Both controllers reached the same acceptance
decisions on this product. No statistical reliability or factory capacity
claim follows from these deliberately selected cases.

Welding sets the pace. The steady gross estimate is 3,600 / (37.6 + 4.6).
Reducing welding time by more than 3.36 s alone would move the limiting
station to fastening. Startup, rundown, rework, consumables, maintenance
and extra handling time can reduce actual output.

## Roll test and failure control

Inspection constructs a separate free rigid chassis from the measured final
poses of both stops, adds four hinged wheels and places a gravity-loaded,
independent bin on top. The model applies a horizontal 5 N force to the
chassis for one second during a two-second run. Acceptance requires more
than 500 mm travel, under 20 mm lateral drift, under 10 mm relative bin
motion, retention of the bin and wheel travel within 10% of chassis travel.
A deliberate near-lock on axle zero of unit 03 caused a reject. Each unit
was retested with the opposite fault condition using the same stop poses.
Free wheels gave about 719 mm travel. A seized wheel gave about 1 mm.
The fault is injected at inspection. It is not a defect rate estimate.

The CAD, assembly model and rolling model have different levels of detail.
CAD uses hollow rails, sleeves and an envelope for each threaded boss.
The line uses simplified collision shapes, a clamped carrier and constrained
cut, weld and thread operations. The rolling model assumes completed joints
are rigid. It approximates masses, tread friction, bearing resistance and
the loaded bin. The CAD does not include the simulated bin contents. These
checks cannot certify structural strength, weld quality or safe operation.

## Reproduce

Use the [project commands](../../README.md) for both controllers and the
movie. To regenerate the CAD, run the following with a Python interpreter
that has access to FreeCAD 1.0 and its Part module.

```sh
python scripts/dolly_cad.py docs/d310
```

The FreeCAD file contains individual named solids. Edit dimensions in the
generator and regenerate for a new nominal assembly. The physics models
must be adjusted separately if dimensions change.
