# Mnehmos Robotic Workshop Constitution

Version 1.0.0 · Ratified 2026-09-13

1. **KISS first.** Each milestone demonstrates one observable capability. Build no
   infrastructure needed only for hypothetical future features.
2. **Simulation owns physical truth.** MuJoCo determines collisions, poses, motion,
   and contacts. An LLM never decides that a physical action succeeded.
3. **Model proposes, system verifies.** Validate the schema and current world before
   execution. Verify the physical outcome before committing success.
4. **Typed capabilities.** Initial authority is workspace and misplaced-tool observation,
   pick, place, and tool-location verification. No unrestricted joint commands.
5. **Reproducibility.** Every randomized scene has a seed. Pin dependencies and reference
   assets. Preserve failure reports and replay commands.
6. **Test physical outcomes.** Cleanup means every tool of the scene's declared catalog
   released, stable, and physically occupying its assigned holder per the holder's
   kind (bench slot, wall peg, or rail post). A plan, receipt, or animation is
   insufficient.
7. **Bounded scope, per scene.** Each scene manifest declares its bounds and the
   verifier enforces them. Scene 001 keeps the v0.1 bounds: one fixed arm, one
   gripper, one work surface, one rack, six wrenches. Scene 002 (spec
   `002-expanded-workshop`, extended by `004-dual-arm-handoff`) declares two arms
   including one hinge-deployed arm that may move simultaneously, an expanded bench
   with wall storage, a 37-tool catalog (metric and SAE wrenches and sockets, levels,
   pry bars), a two-spot handoff pad where the arms' reach overlaps, and a bounded
   clutter profile. No sensing, ROS, hardware, mobile robots, model providers, or
   undeclared arms in either scene.
8. **Repository is memory.** Keep specs, decisions, experiments, failures, and handoffs here.
9. **Propose, validate, commit.** Generated code and commands remain unaccepted until
   relevant deterministic gates pass.
10. **Physical portability.** Simulator APIs stay behind an adapter. Semantic skills and
    task planning remain simulator independent.

Amendments must describe the concrete behavior change, affected verification, and
compatibility consequences. This adapts the engineering doctrine quoted in the brief.

**Amendment 1 (2026-09-13, feature `002-expanded-workshop`)** — Principles 6 and 7 were
amended to permit the expanded workshop. Behavior change: success is defined per scene
manifest catalog and holder kind, and scene 002 declares two arms (one physically
deployed from a stowed hinge mount), a larger work area, wall/slot/rail storage, and a
bounded clutter scatter profile. Affected verification: placement verification
dispatches by holder kind (flat slot, hanging peg, seated rail post); deploy/stow are
semantic actions with physical arrival verification; clutter outcomes must be honest
per-seed failures or successes. Compatibility: scene 001 behavior, report semantics,
and command lines are unchanged; scene selection defaults to 001. See
`specs/002-expanded-workshop/` for the governing spec and plan.

**Amendment 2 (2026-09-13, feature `004-dual-arm-handoff`)** — Principle 7's scene-002
bounds were extended. Behavior change: both declared arms may move during the same
simulated time; scene 002 declares a two-spot handoff pad where the arms' reach overlaps;
the arm that can reach a tool may stage it on the pad for the arm that owns its holder
(the internal `stage` capability joins `park` as a narrow typed action); the catalog is
37 tools (feature 003 added two levels and two pry bars). Affected verification: staging
is physically verified (pad support, spot distance, orientation, rest) and never counts
as storage; simultaneous motion is guarded by time-synchronized swept checks against the
other arm's in-flight motion, an exclusive shared-zone lease, and the unchanged live
contact guard; reports record per-arm motion intervals, handoffs, and simultaneity.
Compatibility: scene 001 behavior, reports, and command lines are unchanged, with
bit-identical seeded physics; feature 002's requirements for serialized shared-zone motion
and no arm-to-arm handoffs are superseded by `specs/004-dual-arm-handoff/`.

**Amendment 3 (2026-09-14, feature `005-arm-awareness-recovery`)** — Principles 3 and 6
are clarified for scene 002 recovery. Behavior change: arms publish intended motion, slow or
yield on measured clearance, and recover from arm–arm contact, a carried tool bumping another
tool, and a knocked stored tool (contact deeper than 5 mm, or robot contact with bench, wall, or
storage, still ends the run); an ordinary failed job is a blocker that withdraws only the
affected arm and is retried (3 attempts per tool, 12 blockers per run) while the other arm keeps
working. Affected verification: success still requires every catalog tool physically verified
in its holder after settling; every recovery and blocker is reported as an incident and a run
with incidents is never reported incident-free. Compatibility: scene 001 stops on the first
failed verification exactly as before, with bit-identical seeded physics. See
`specs/005-arm-awareness-recovery/`.

**Amendment 4 (2026-12-27, feature `008-dual-body-tool-belt`)** — Principle 7 gains a third
declared scene, the dual-body robot. Behavior change: the scene declares one robot with
two torsos on the forks of an extended-reach forklift, four arms, eight belt tools, two beam stands,
and one I-beam, or one roof beam and two stand-in building frames. The forklift drives along one
straight line; this is the only mobile base any scene permits. Wrists lock onto hands through sliding pawls and contact; no weld or other constraint
may join a hand to a wrist. Affected verification: attaching, returning, lifting,
and carrying are each accepted from live contacts and poses. Compatibility: scenes 001 and 002, their
reports, and their command lines are unchanged; this scene has its own script and is not in
the launcher registry. See `specs/008-dual-body-tool-belt/`.

**Amendment 5 (2026-12-27, feature `009-first-bay-erection`)** — Principle 7 gains another
declared scene: a full-scale first bay of the E40 metal building, erected by a stand-in truck
crane. Steel is held by clamp contact alone. Point constraints stand for bolts and switch on
only at a joint whose live hole offsets pass its clearance gate, where the steel already sits.
A joint coupling stands for the thread of each bolt the robot drives; only turning advances it.
Bracing rods are tendons that can only pull and stay slack until fitted and tightened.
The robot's two rods are carried and seated by contact; only turning a take-up shortens them.
Affected verification: grip, fit, contact, tipping, and push tests with
no-bolts and no-rods controls.
The dual-body robot of amendment 4 may join this scene and share its physics state.
Compatibility: scenes 001 and 002 are unchanged; this scene has its own script and is not in
the launcher registry. See
`specs/009-first-bay-erection/`.
