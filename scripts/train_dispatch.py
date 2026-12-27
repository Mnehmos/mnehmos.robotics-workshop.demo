"""Fit a local time estimator on the two specified 12-arm attention runs."""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.robotics.dispatch import features, fit
from workshop.robotics.kitting import orders
from workshop.robotics.relay import Layout


def train(rows):
    x, y = [], []
    for shape, seed in [("ring", 7), ("jitter", 83)]:
        (row,) = [
            r
            for r in rows
            if r["controller"] == "attention"
            and r["shape"] == shape
            and r["seed"] == seed
            and r["n"] == 12
            and not r["offline"]
            and not r.get("learned", False)
            and r["success"]
        ]
        layout = Layout(12, row["pitch"], seed, shape)
        jobs = orders(layout)
        base, yaw, _, _ = layout.geometry()
        starts = {}
        for t, i, j, event in row["events"]:
            if event == "start":
                starts[i, j] = t
            if event == "stored":
                x.append(features(base, yaw, i, jobs[j]))
                y.append((t - starts[i, j]) / 100)
    assert len(x) == 48
    return fit(x, y)


if __name__ == "__main__":
    print(
        json.dumps(
            train(
                [json.loads(line) for line in Path(sys.argv[1]).read_text().splitlines()]
            ).tolist()
        )
    )
