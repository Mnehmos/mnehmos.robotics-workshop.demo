"""Check the published event logs, paired inputs, dispatch decisions and timing errors."""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.robotics.dispatch import features, predict
from workshop.robotics.kitting import orders
from workshop.robotics.relay import Layout


def audit(row, weights):
    layout = Layout(row["n"], row["pitch"], row["seed"], row["shape"], row["depth"])
    jobs = orders(layout)
    base, yaw, _, _ = layout.geometry()
    for job, (tool, release) in zip(jobs, row["orders"], strict=True):
        assert tool == job.tool.id
        assert release == (100 if row.get("batch") else job.release)
    assert not (row.get("learned") and row.get("prefer_own"))
    rejected = set()
    first_attempts = set()
    decisions = []
    busy = set()
    held = set()
    offline = set(row["offline"])
    starts = {}
    errors = []
    counts = [0] * layout.n
    placed = set()
    for t, i, j, event in row["events"]:
        if event not in ("stored", "offline"):
            assert i not in offline and i not in busy
            assert (i, j) not in rejected
            if (t, i) not in first_attempts and "decisions" in row:
                first_attempts.add((t, i))
                options = sorted(
                    (row["orders"][k][1], k)
                    for bay in (i, (i - 1) % layout.n)
                    for k in (2 * bay, 2 * bay + 1)
                    if row["orders"][k][1] <= t
                    and bay not in held
                    and k not in placed
                    and (i, k) not in rejected
                )
                fifo = options[0][1]
                if row.get("learned"):
                    options.sort(
                        key=lambda opt: -predict(features(base, yaw, i, jobs[opt[1]]), weights)
                    )
                if row.get("prefer_own"):
                    options.sort(key=lambda opt: jobs[opt[1]].bay != i)
                assert options[0][1] == j
                if len(options) > 1:
                    decisions.append([t, i, fifo, j])
            if event != "start":
                rejected.add((i, j))
        if event == "start":
            assert jobs[j].bay in (i, (i - 1) % layout.n)
            assert t >= row["orders"][j][1] and i not in offline
            assert jobs[j].bay not in held and i not in busy and j not in placed
            held.add(jobs[j].bay)
            busy.add(i)
            starts[i, j] = t
        if event == "offline":
            assert i == row["retire"] and counts[i] == 1
            offline.add(i)
        if event == "stored":
            held.remove(jobs[j].bay)
            busy.remove(i)
            placed.add(j)
            counts[i] += 1
            estimate = predict(features(base, yaw, i, jobs[j]), weights)
            errors.append(abs(estimate - (t - starts[i, j]) / 100))
    assert counts == row["by_arm"]
    assert set(row["verified"]) <= placed
    kits = sum({2 * b, 2 * b + 1} <= set(row["verified"]) for b in range(layout.n))
    assert kits == row["kits"]
    if row["success"]:
        assert not held and not busy and kits == layout.n
        assert len(starts) == row["grips"] == row["lifts"] == 2 * layout.n
    assert decisions == row.get("decisions", [])
    changes = sum(x != y for _, _, x, y in decisions)
    return changes, len(decisions), float(np.mean(errors)) if errors else None


if __name__ == "__main__":
    docs = Path(__file__).resolve().parents[1] / "docs"
    weights = np.array(json.loads((docs / "dispatch.json").read_text()))
    pairs = {}
    for line in (docs / "kitting-results.jsonl").read_text().splitlines():
        r = json.loads(line)
        key = (
            r["n"],
            r["pitch"],
            r["depth"],
            r["shape"],
            r["seed"],
            r["fixture"],
            tuple(r["offline"]),
            r["retire"],
            r.get("batch", False),
        )
        inputs, arms = pairs.setdefault(key, (r["orders"], set()))
        assert inputs == r["orders"]
        mode = "learned" if r.get("learned") else r["controller"]
        if r.get("prefer_own"):
            mode += "_own"
        assert mode not in arms
        arms.add(mode)
        print(key, mode, r["kits"], r["time_s"], audit(r, weights))
    assert all({"baseline", "attention"} <= arms for _, arms in pairs.values())
