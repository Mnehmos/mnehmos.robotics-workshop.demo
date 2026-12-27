# Robotic workshop engineering contract

Read `specs/001-hardmount-wrench-rack/spec.md`, its plan, and
`docs/architecture/ARCHITECTURE_CARD.md` before changing physical behavior.

- Keep one observable capability per scene. Scene 001: six seeded wrenches returned to their
  correct holders. Scene 002: all 37 catalog tools stored by two arms moving at the same
  time, handing tools the storing arm cannot reach across a two-spot pad
  (`specs/004-dual-arm-handoff/`, `docs/decisions/004-dual-arm-handoff.md`).
- The dual-body robot (`specs/008-dual-body-tool-belt/`, `scripts/run_dual_body.py`) is a separate
  scene: four wrists swap belt tools through contact-only locks and share one beam lift.
- The first-bay erection (`specs/009-first-bay-erection/`, `scripts/erect_bay.py`) is a separate
  full-scale scene. Steel is held by clamp contact; constraints only stand for bolts, after a
  measured fit check, and for the threads of the bolts the robot drives. Bracing rods are
  tendons that only pull, fitted after a clearance and squareness check. The left wall's two are
  also bodies the robot hangs in brackets; turning their take-up shortens the tendon.
- Observation commits grasp bookkeeping per arm: a worker commits only its own arm
  (`observe(commit=arm_id)`); displays, reports, and UI polls always use `commit=False`.
- MuJoCo owns physical truth. Never write live object poses during pick/place, use a weld
  grasp, disable tool gravity, or equate an action receipt with task success. Scene reset
  and separate IK/collision scratch data are the pose-writing boundaries.
- Skills and planners consume typed observations and narrow capabilities, not joint arrays.
- Validate semantic actions, workspace, IK, joint limits, and collisions. A failed motion,
  grasp, or placement verification stops that job. Scene 001 stops the run; scene 002 treats it
  as a bounded, reported blocker (withdraw the arm, re-observe, retry; see spec 005 FR-020).
  Never report success without physical verification; preserve the seed and honest report.
- Physics changes need physical outcome tests. Preserve failed seeds as regression cases.
- Setup: `uv sync --frozen --extra dev --extra video`.
- Gates: `uv run ruff check src tests scripts`, `uv run ruff format --check src tests scripts`,
  `uv run pytest`, and `uv run python scripts/verify.py` for motion changes.
- Regenerate `sim/scenes/wrench_bench.xml` after changing the scene composer.
- Keep the vendored Panda immutable. Adapt it in `robotics/scene.py`; retain its license
  and hashes and record assumptions in `docs/decisions/001-physics-baseline.md`.
- Local tests, visual inspection, hosted CI, and hardware validation are separate claims.
- Preserve unrelated work. No sensing, ROS, real hardware, cloud services, or extra robots
  unless a subsequent feature explicitly requires them.

The local Bible adaptation is `.agents/skills/vibe-coders-bible/SKILL.md`. Spec Kit v1.0.6
is installed as project-local skills and templates through pinned `uvx`, not globally.
