"""Run scene 002 on seeds 0-19; save each report and checkpoint the summary."""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.learning.policy import load_policy
from workshop.sweep import sweep


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, nargs="+", default=list(range(20)))
    parser.add_argument("--serial", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("artifacts/awareness-sweep.json"))
    parser.add_argument(
        "--compare", type=Path, help="A previous summary, including serial baselines"
    )
    parser.add_argument("--controller", choices=("analytic", "neural"), default="analytic")
    args = parser.parse_args()
    previous = json.loads(args.compare.read_text(encoding="utf-8")) if args.compare else None
    try:
        summary = sweep(
            args.seeds,
            args.output,
            serial=args.serial,
            previous=previous,
            policy=load_policy(args.controller),
        )
    except ValueError as exc:
        parser.error(str(exc))
    return 0 if summary["passed"] == summary["total"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
