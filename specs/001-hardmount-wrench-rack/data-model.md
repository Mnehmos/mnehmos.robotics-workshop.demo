# Data model

Units: metres, radians, and simulation seconds. Tabletop z=0. IDs are `wrench_8` through
the six specified sizes, with corresponding `slot_` IDs.

- `Slot`: ID, assigned tool, target xyz and yaw.
- `ToolState`: ID, size, home slot, measured xyz/yaw/speed, stored and held flags.
- `WorkspaceState`: seed, simulation time, immutable tools, held tool ID.
- `Receipt`: executed capability, tool ID, verified result, simulation time.
- `Proposal`: enumerated action, exact string arguments, observation timestamp for motion.
- Run JSON: schema/demo/MuJoCo versions, UTC report time, seed, status, initial/final
  observations, per-action observations, grasp evidence, checked segments, error, replay.
