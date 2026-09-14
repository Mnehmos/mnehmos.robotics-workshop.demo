---
name: vibe-coders-bible
description: Apply the local proposal-validation doctrine when changing this robotic workshop's physical executor, semantic skill boundary, or verification gates.
---

# Workshop doctrine

This is a local adaptation of doctrine quoted in the demo brief, not an import of the
complete upstream Vibe Coder's Bible.

Read `AGENTS.md` and `docs/architecture/ARCHITECTURE_CARD.md` from the repository root.
Use `specs/001-hardmount-wrench-rack/` for the current feature.

Treat model output as a proposal. The schema and live world preconditions must accept
it before the adapter may move. A receipt does not prove storage: require the observed
pose, orientation, velocity, release, and rack contact to satisfy the physical verifier.

Keep changes scoped to the requested capability. Record changed assumptions and failed
seeds. Run relevant physical gates before claiming acceptance. A failed run must produce
an honest report and stop; do not alter physics to satisfy the report.

For handoffs, record versions, seed, reproduction command, observed result, and remaining
uncertainty in `docs/handoffs/`. Distinguish numerical tests, visual acceptance, hosted CI,
and physical hardware evidence.
