# ADR 001 · Physical baseline

Accepted 2026-09-13. The Menagerie Panda is a virtual reference, not a hardware selection.
Its XML and meshes remain byte-identical to the provenance manifest.

Tabletop z=0; rack top z=0.012 m; primitive wrenches are 10 mm thick with density 2200 kg/m³.
Size varies jaw opening, ring diameter, length, and end-cradle spacing. These are demo
assumptions, not measurements of real tools.

Robot links use gravity compensation and reference position servos. The gripper tendon
uses stiffness 1000 N/m, damping 20, force bound 40 N, and pad friction 1.8. Wrenches retain
gravity and free joints. Real contact friction carries them. Placement uses measured grasp
offset; transfer clearance is 0.24 m.

An early seed-0 layout put a handle near (0.236, -0.096), radius 0.255 m. Downward IK could
not satisfy the elbow limit, including through the descent. The sampler now requires
radius >=0.31 m. This geometric validity constraint applies to every seed; seed 0 remains
a regression test. Oriented spawn footprints also reserve open-gripper clearance.

This milestone does not solve overlapping piles. LLM provider work follows the verified
baseline and must use the same semantic and physical boundaries.

## Separate shared-station experiment

The [relay benchmark](../relay.md) reuses the pinned Panda through the workshop
composer. Mesh names are shared across instances. Simulation omits visual-only
meshes and retains the collision meshes and explicit body inertias. Blocks are
unattached free bodies. The synchronization policy and placement test are specific
to this benchmark and have no effect on scene 001 or 002. The solver now accepts
an explicit opt-out of uniform retries for controlled comparisons. Existing callers
keep their previous retry policy.
