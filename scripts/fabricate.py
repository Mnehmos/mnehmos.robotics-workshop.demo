"""Simulate a four-arm skid assembly and export a replay and test report."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.robotics.fab import Cell


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--controller", choices=["attention", "baseline"], default="attention")
    p.add_argument("--trace", type=Path)
    p.add_argument("--report", type=Path)
    p.add_argument("--tooled", action="store_true")
    a = p.parse_args()
    cell = Cell(a.controller, a.tooled)
    report = cell.run()
    if a.trace:
        q, meta = zip(*cell.frames, strict=True)
        np.savez_compressed(a.trace, qpos=q, labels=json.dumps(meta), report=json.dumps(report))
    if a.report:
        a.report.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
