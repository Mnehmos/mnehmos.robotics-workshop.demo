# 001 · Hardmount wrench rack

Status: deterministic v0.1 baseline implemented; model-provider work is a later milestone.

A fixed Franka Panda autonomously returns six scattered metric combination wrenches
(8, 10, 12, 13, 14, and 17 mm) to their assigned locations in a single rack.

## Acceptance criteria

- A checkout boots with pinned dependencies and bundled reference assets.
- One fixed arm, parallel gripper, workbench, rack, and six gravity-driven free wrenches.
- A 32-bit unsigned seed reproduces valid starting positions and yaw angles. Different
  seeds vary both; these are physical initial conditions, not prerecorded trajectories.
- Picks require bilateral finger contact and measured lift. Use IK and actuator targets;
  no tool teleporting, weld grasp, or kinematic carrying.
- Place releases and verifies assigned xyz/yaw, upright orientation, low speed, and rack
  contact. All six must remain stored after settling.
- The baseline re-observes after each action and needs no LLM or API key.
- Reject invalid actions/IDs, wrong slots, occupied grippers, stale proposals, unreachable
  targets, and unintended robot collisions. Failed runs stop and preserve replay evidence.
- Provide interactive run/pause/reset/new seed/stop, orbit/zoom, progress, headless JSON
  reports with honest exit status, and physical scenario tests.

Non-goals: sensing, splats, ROS, hardware, extra robots, arbitrary piles/overlap, realistic
metallurgy, or universal motion planning. No model provider is connected in this milestone.
