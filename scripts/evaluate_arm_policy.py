"""Score arm policies in closed loop on workshop arms and on arms they never trained on.

Every policy gets the same held-out starts and goals and the same step budget. A goal counts
as reached only by the adapter's own test (0.4 mm and 3 mrad). This measures kinematics, not
physics: ``scripts/verify.py --controller neural`` measures the real scenes.
"""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import numpy as np

from workshop.learning import network
from workshop.learning.goals import (
    least_squares,
    reached,
    tile,
    workshop_arms,
    workshop_configurations,
)
from workshop.learning.kinematics import LIMIT_MARGIN, forward
from workshop.robotics.scene import ROOT


def suites(count: int, seed: int) -> dict:
    rng = np.random.default_rng(seed)
    result = {}
    for arm_id, arm in workshop_arms().items():
        solved = workshop_configurations(arm_id, arm, 2 * count, rng)
        result[arm_id] = (tile(arm, count), solved[:count], solved[count:])
    unseen = json.loads((ROOT / "sim/policies/unseen_arms.json").read_text(encoding="utf-8"))
    for name, entry in unseen["arms"].items():
        arm = {k: np.array(v) for k, v in entry.items() if k not in ("label", "path")}
        low, high = arm["lo"] + LIMIT_MARGIN, arm["hi"] - LIMIT_MARGIN
        start, goal = low + (high - low) * rng.random((2, count, 7))
        result[name] = (tile(arm, count), start, goal)
    return result


def score(arm, q, goal, advance, steps: int) -> dict:
    goal_p, goal_r, _, _ = forward(np, arm, goal)
    done_at = np.full(len(q), np.inf)
    for t in range(1, steps + 1):
        q = advance(q, goal_p, goal_r)
        hit = reached(arm, q, goal_p, goal_r)
        done_at = np.where(hit & np.isinf(done_at), t, done_at)
    hit = np.isfinite(done_at)
    miss = np.linalg.norm(forward(np, arm, q)[0] - goal_p, axis=-1)
    return {
        "reached": round(float(hit.mean()), 4),
        "median_steps": float(np.median(done_at[hit])) if hit.any() else None,
        "median_error_mm": round(float(np.median(miss)) * 1000, 3),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("policies", type=Path, nargs="+")
    parser.add_argument("--goals", type=int, default=400)
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--seed", type=int, default=90001, help="Held-out goal seed")
    parser.add_argument("--output", type=Path, default=Path("artifacts/policy-evaluation.json"))
    args = parser.parse_args()
    tests = suites(args.goals, args.seed)
    results = []

    def record(meta, scores):
        results.append({**meta, "scores": scores})
        cells = "  ".join(f"{k} {v['reached']:6.1%}" for k, v in scores.items())
        name = f"{meta['kind']}-{meta.get('arms', '')}-{meta.get('seed', '')}"
        print(f"{name:22s} {meta.get('parameters', 0):7d}  {cells}", flush=True)

    record(
        {"kind": "analytic"},
        {
            name: score(
                arm, q, goal, lambda q, p, r, a=arm: least_squares(a, q, p, r, 1), args.steps
            )
            for name, (arm, q, goal) in tests.items()
        },
    )
    for path in args.policies:
        params, meta = network.load(path)
        scores = {}
        for name, (arm, q, goal) in tests.items():

            def advance(q, p, r, arm=arm, params=params):
                return network.advance(np, params, arm, q, p, r)[0]

            scores[name] = score(arm, q, goal, advance, args.steps)
        record({**meta, "file": path.name}, scores)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    summary = {"goals": args.goals, "steps": args.steps, "goal_seed": args.seed, "results": results}
    args.output.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
