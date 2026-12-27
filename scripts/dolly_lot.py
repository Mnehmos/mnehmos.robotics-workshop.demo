"""Simulate and schedule six traceable parts-bin dollies per controller."""

import argparse
import json
from pathlib import Path

import numpy as np
from dolly import make

from workshop.robotics.line import schedule


def main():
    p = argparse.ArgumentParser()
    p.add_argument("output", type=Path)
    p.add_argument("--reuse", action="store_true")
    args = p.parse_args()
    folder = args.output
    folder.mkdir(exist_ok=True, parents=True)
    for controller in ["attention", "baseline"]:
        rows = []
        for i in range(6):
            if not args.reuse:
                make(i, controller, folder)
            with np.load(folder / f"{controller}{i}.npz") as data:
                r = json.loads(str(data["report"]))
            assert r["serial"] == i + 1 and r["controller"] == controller
            rows.append(r)
        report = schedule(rows)
        report["builds"] = rows
        (folder / f"lot-{controller}.json").write_text(json.dumps(report, indent=2) + "\n")
        print(
            controller,
            report["elapsed_s"],
            report["mean_work_s"],
            report["ready"],
            report["steady_gross_per_h"],
        )


if __name__ == "__main__":
    main()
