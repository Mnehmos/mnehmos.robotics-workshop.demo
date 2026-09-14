# Quickstart: validating simultaneous dual-arm cleanup

Phase 1 output. Runnable checks that prove the feature end to end. Commands run from the
repository root on Windows PowerShell or a POSIX shell.

## Prerequisites

```powershell
uv sync --frozen --extra dev --extra video
```

## 1 · Scene 001 is unchanged (FR-016, SC-008)

```powershell
uv run --extra dev pytest -q tests/scenarios/test_wrench_cleanup.py
uv run python scripts/run_demo.py --scene 001 --headless --seed 8
```

Expected: 4 scenario seeds pass; seed 8 reports `COMPLETE | scene 001 | … | 6/6 stored`, and
its final physics equals the stored baseline report (see tasks for the equality check).

## 2 · Every tool is storable in isolation (FR-002, SC-006)

```powershell
uv run python scripts/survey_storage.py --scene 002 --seed 7
```

Expected: `37/37 stored in isolation`, listing each tool's region, arm, and holder.

## 3 · A full simultaneous cleanup with handoffs (SC-001 to SC-004)

```powershell
uv run python scripts/run_demo.py --scene 002 --headless --seed 7
```

Expected summary: `COMPLETE | scene 002 | clear | seed 7 | 37/37 stored | handoffs ≥ 8 |
simultaneity ≥ 40%`. The report in `artifacts/run-002-7.json` contains `motion_intervals`,
`handoffs`, and zero rejected contacts. Repeat for seeds 0 and 1, or run:

```powershell
uv run --extra dev pytest -q -m scenario tests/scenarios/test_dual_arm_cleanup.py
```

## 4 · Simultaneous is faster than one-at-a-time (SC-005)

```powershell
uv run python scripts/run_demo.py --scene 002 --headless --seed 7 --serial --report artifacts/run-002-7-serial.json
```

Expected: the simultaneous run's final `simulation_time` is at least 30% lower than the
serial run's for the same seed.

## 5 · Watch it (SC-007, FR-018)

```powershell
uv run python scripts/run_demo.py
```

Choose **Expanded workshop**, press Space. Expected: both arms move at the same time; the
sidebar shows ARM 1 and ARM 2 action lines updating independently and handoff progress;
frame rate stays ≥ 30 fps at 1×. Press V before Space to record.

## 6 · Gates

```powershell
uv run --extra dev ruff check src tests scripts
uv run --extra dev ruff format --check src tests scripts
uv run --extra dev pytest -q
uv run python scripts/check_viewer.py
uv run python scripts/export_scene.py
```
