"""Erect the first bay of the 40 ft metal building with the stand-in crane.

uv run python scripts/erect_bay.py --report artifacts/erection.json
uv run python scripts/erect_bay.py --record artifacts/erection.npz
uv run python scripts/erect_bay.py --robot --record artifacts/first-bay-robot.npz
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.robotics.dual_body_control import DualBodyError  # noqa: E402
from workshop.robotics.erection_control import ErectionError, Erector  # noqa: E402
from workshop.robotics.first_bay import FirstBay  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0, help="delivery position error seed")
    parser.add_argument(
        "--robot", action="store_true", help="the dual-body robot sets the left roof beams"
    )
    parser.add_argument("--report", type=Path)
    parser.add_argument("--record", type=Path, help="save poses for render_erection.py")
    args = parser.parse_args()
    run = (FirstBay if args.robot else Erector)(args.seed, record_hz=30 if args.record else 0)
    crane = run.crane if args.robot else run
    failure = None
    try:
        run.sequence()
    except (ErectionError, DualBodyError) as error:
        failure = str(error)
    report = run.report() | {"completed": failure is None, "failure": failure}
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=1) + "\n")
    if args.record:
        args.record.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            args.record,
            frames=np.array(crane.frames),
            events=json.dumps(crane.events),
            **{f"sway_{kind}": np.array(rows) for kind, rows in crane.sway.items()},
        )
    print(
        f"seed {args.seed}: {report['joints_bolted']}/{report['joints_total']} joints bolted "
        f"in {report['simulated_seconds']} s; push test {report['push_bolted_mm']} mm bolted, "
        f"{report['push_unbolted_mm']} mm unbolted; {report['rods_tight']}/{report['rods_total']} "
        f"rods tight, sway {report['sway_braced_mm']} mm braced, "
        f"{report['sway_unbraced_mm']} mm unbraced" + (f"; FAILED {failure}" if failure else "")
    )
    return failure is not None


if __name__ == "__main__":
    raise SystemExit(main())
