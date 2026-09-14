# Contract: CLI, menu, and run reports

Phase 1 output.

## CLI (`scripts/run_demo.py`)

| Flag | Meaning | Default |
|------|---------|---------|
| `--scene ID` | Scene id from the registry (`001`, `002`) | `001` (v0.1 compatibility) |
| `--list-scenes` | Print id, title, blurb; exit 0 | — |
| `--clutter` | Use the clutter scatter profile (scene 002 only) | off |
| `--seed`, `--headless`, `--start`, `--speed`, `--report`, `--record`, `--replay` | v0.1 meaning, unchanged | v0.1 defaults |

- `--clutter` with an unsupported scene: argument error, exit 2.
- `--replay` reads `scene` (default `001` when absent) and `seed` from the report.
- Exit codes: 0 verified success, 1 physical failure/cancel, 2 usage error (v0.1 rule).

## Viewer menu

- Launch opens the scene menu: list of registered scenes (title + blurb + capability),
  Up/Down or click to move, Enter/click to start, Esc closes.
- `M` in a scene exits to the menu: active run cancelled, evidence saved, adapter
  rebuilt for the next selection.
- `V` toggles recording: when armed, the next run started with Space/button is captured
  from run start; capture finalizes when the run ends (complete, failed, cancelled) and
  the MP4 is written next to the run report (`record-SEED.mp4`, or `record-002-SEED.mp4`
  for scene 002). Recording reuses the run's executor frames and never advances or
  alters physics; if the video extras are not installed the toggle reports the missing
  dependency and disarms instead of failing the run.
- All v0.1 in-scene keys (Space/N/R/X/C/±/S/Esc) keep their meaning.

## Run report (schema v2)

Superset of v0.1: every existing key keeps its name and meaning. Additions:

```json
{
  "schema_version": 2,
  "scene": "002",
  "scatter_profile": "clutter",
  "actions": [{"action": "deploy_arm", "subject": "arm2", "arm_id": "arm2",
                "verified": true, "simulation_time": 3.2, "state": {}}],
  "arm_states_final": {"arm1": "working", "arm2": "working"},
  "replay": "python scripts/run_demo.py --headless --scene 002 --seed 7"
}
```

- Scene 001 reports set `"scene": "001"` (schema_version 2) and otherwise match v0.1
  semantics.
- History preservation (`artifacts/history/`) unchanged; filenames gain the scene id
  (`run-002-7.json` for scene ≠ 001; scene 001 keeps `run-7.json`).

## Scene registry (in-repo API)

`workshop.scenes`: ordered `SCENES` tuple of `SceneManifest`; `get_scene(id)` raises a
typed error for unknown ids. The registry is the single source for menu, CLI defaults,
planner bounds, and sidebar rendering.
