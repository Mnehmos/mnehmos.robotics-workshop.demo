# 007 · Learned arm control

Status: implemented as an opt-in controller; the analytic solver stays the default.

One small neural network decides the joint positions of every arm in the workshop. It replaces
the analytic inverse kinematics behind `solve_ik`; skills, planners, motion timing, collision
preflight, contact guards, and physical verification are unchanged.

## Requirements

- **FR-001** `--controller neural` uses the network for every pose solve in either scene. There is
  no analytic fallback; a pose the network cannot reach is reported as unreachable.
- **FR-002** The network proposes; MuJoCo decides. A proposal is used only if the simulator's own
  kinematics put the gripper within 0.4 mm and 3 mrad and the arm does not touch itself. The
  existing swept-path preflight and live contact guard then apply as before.
- **FR-003** Success still means physical verification of every tool. The network has no say in it.
- **FR-004** One weight file serves every arm. An arm is described by its screw table, read from
  the compiled model at start-up, so a new mount needs no training.
- **FR-005** The runtime needs only NumPy. JAX is confined to the `train` extra.
- **FR-006** Training is self-supervised through differentiable kinematics, seeded, and runs on a
  CPU. The analytic solver is used only to keep training goals reachable.
- **FR-007** Reports name the controller, its training set, and its solve counts; replay commands
  carry `--controller neural`.
- **FR-008** With the default controller, seeded physics is unchanged.

## Non-goals

Learned task planning, learned timing or torque, perception, obstacle-aware arm shapes, new robots
in a scene, and any hardware claim. The arms in `sim/policies/unseen_arms.json` are kinematic
tables for evaluation only.
