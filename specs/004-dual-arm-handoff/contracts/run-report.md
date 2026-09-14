# Contract: Run report additions (schema v3)

Phase 1 output. Superset of the schema-v2 report in
`specs/002-expanded-workshop/contracts/cli-and-reports.md`; every v2 key keeps its name and
meaning. Scene 001 reports are unchanged apart from `schema_version` and `execution_mode`.

## Additions

```json
{
  "schema_version": 3,
  "execution_mode": "simultaneous",
  "motion_intervals": {
    "arm1": [[0.0, 1.42], [1.57, 2.9]],
    "arm2": [[0.0, 4.4], [4.8, 6.1]]
  },
  "simultaneity": 0.63,
  "handoffs": [
    {
      "tool_id": "wrench_m12",
      "staged_by": "arm2",
      "spot_id": "pad_left",
      "staged_at": 41.2,
      "collected_by": "arm1",
      "stored_at": 55.9
    }
  ],
  "actions": [
    {"action": "stage", "subject": "wrench_m12", "arm_id": "arm2", "spot_id": "pad_left",
     "verified": true, "simulation_time": 41.2, "state": {}}
  ]
}
```

- `execution_mode`: `blocking` (scene 001), `simultaneous` (default for multi-arm scenes), or
  `serial` (`--serial`: same planner, at most one arm moving at a time).
- `motion_intervals`: per arm, merged simulated-time intervals during which that arm was
  executing a motion segment (arm servo or hinge swing).
- `simultaneity`: overlap of both arms' motion time divided by the union of their motion
  time, rounded to 3 decimals; `null` for single-arm scenes.
- `handoffs`: one entry per staged tool, completed when its storing arm verifies the place.
  Incomplete handoffs at a failure keep `stored_at: null`.

## CLI

| Flag | Meaning |
|------|---------|
| `--serial` | Multi-arm scenes only: one arm moving at a time (SC-005 baseline). Rejected with exit 2 for single-arm scenes. |

Headless summary line appends `handoffs N | simultaneity P%` for multi-arm scenes.
