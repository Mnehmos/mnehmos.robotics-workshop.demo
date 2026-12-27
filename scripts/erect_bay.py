"""Erect the first bay of the 40 ft metal building with the stand-in crane.

uv run python scripts/erect_bay.py --report artifacts/erection.json
uv run python scripts/erect_bay.py --record artifacts/erection.npz
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.robotics.erection_control import ErectionError, Erector  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0, help="delivery position error seed")
    parser.add_argument("--report", type=Path)
    parser.add_argument("--record", type=Path, help="save poses for render_erection.py")
    args = parser.parse_args()
    run = Erector(args.seed, record_hz=30 if args.record else 0)
    failure = None
    try:
        run.sequence()
    except ErectionError as error:
        failure = str(error)
    report = run.report() | {"completed": failure is None, "failure": failure}
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=1) + "\n")
    if args.record:
        args.record.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.record, frames=np.array(run.frames), events=json.dumps(run.events))
    print(
        f"seed {args.seed}: {report['joints_bolted']}/{report['joints_total']} joints bolted "
        f"in {report['simulated_seconds']} s; push test {report['push_bolted_mm']} mm bolted, "
        f"{report['push_unbolted_mm']} mm unbolted" + (f"; FAILED {failure}" if failure else "")
    )
    return failure is not None


if __name__ == "__main__":
    raise SystemExit(main())
