"""Run a deterministic physical regression sweep and persist every outcome."""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.robotics.adapter import MujocoAdapter
from workshop.robotics.attention import CONTROLLERS
from workshop.runner import Run


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--seeds", type=int, nargs="+", default=[0, 1, 2, 7, 19, 42, 73, 101, 2026, 9999]
    )
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--controller", choices=CONTROLLERS, default="baseline")
    args = parser.parse_args()
    if args.output is None:
        directory = Path("artifacts")
        if args.controller != "baseline":
            directory /= args.controller
        args.output = directory / "verification.json"
    outcomes = []
    adapter = MujocoAdapter(args.seeds[0], controller=args.controller)
    for index, seed in enumerate(args.seeds):
        if index:
            adapter.reset(seed)
        run = Run(adapter)
        success = run.execute()
        path = args.output.parent / f"run-{seed}.json"
        run.save(path)
        result = {
            "seed": seed,
            "success": success,
            "stored": adapter.observe().stored_count,
            "error": run.error,
            "wall_seconds": round(run.elapsed, 3),
            "report": path.name,
        }
        outcomes.append(result)
        print(json.dumps(result), flush=True)
    summary = {
        "controller": args.controller,
        "passed": sum(item["success"] for item in outcomes),
        "total": len(outcomes),
        "outcomes": outcomes,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return 0 if summary["passed"] == summary["total"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
