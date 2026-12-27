"""Run a single MuJoCo build or a lot of indexed builds and acceptance tests."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.robotics.line import Line, inspect


def make(serial, controller, output):
    offset = [0, 0.00025, -0.00025, 0.00040, -0.0004, 0.0001][serial % 6]
    line = Line(controller, offset)
    r = line.run()
    r["serial"] = serial + 1
    q, meta = zip(*line.frames, strict=True)
    r["inspection"], qc = inspect(r["poses"], serial == 2)
    r["countercheck"], _ = inspect(r["poses"], serial != 2)
    np.savez_compressed(
        output / f"{controller}{serial}.npz",
        qpos=q,
        labels=json.dumps(meta),
        report=json.dumps(r),
        qc=qc,
    )
    print(r["inspection"], flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("serial", type=int)
    p.add_argument("output", type=Path)
    p.add_argument("--controller", choices=["baseline", "attention"], default="attention")
    a = p.parse_args()
    a.output.mkdir(exist_ok=True, parents=True)
    make(a.serial - 1, a.controller, a.output)
