# Implementation plan

Python 3.12+, MuJoCo 3.13.0, NumPy, pytest, GLFW. Exact dependencies in `pyproject.toml`;
transitive resolution in `uv.lock`. Preserve pinned Menagerie XML and meshes unmodified.

| Layer | Responsibility |
|---|---|
| `world` | Immutable observations, slot definitions, seeded clear layouts |
| `robotics/scene.py` | Compose the reference Panda and primitive workshop MJCF |
| `robotics/adapter.py` | Physics ownership, IK, joint paths, contacts, verification |
| `skills` | Simulator-independent protocol, preconditions, verified receipts |
| `planning` | Re-observe and choose the next baseline action |
| `agent` | Strict JSON proposals, freshness checks, capability dispatch |
| `runner` | Run lifecycle, evidence, outcomes, replay reports |
| `viewer`, `display`, `recording` | Native controls and actual-frame export |

Use approach, descent, closure, bilateral contact check, lift, clearance transfer, descent
to assigned cradle, release, withdrawal, and settling verification. Check joint paths in
separate scratch data; command live position servos with robot gravity compensation.

The spawn region excludes the inner workspace and reserves open-gripper clearance.
Viewer and headless tests share the executor. Pause freezes simulation; reset starts a
new seeded scenario. Bundle assets in both the source distribution and installed wheel.
