"""Run identical shared-station layouts with both solvers, without fallback."""

import argparse
import json
import math
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.robotics.adapter import MotionError, MujocoAdapter
from workshop.robotics.relay import Layout, Relay, plan


def cases(group):
    if group == "scale":
        for n in (8, 10, 12, 16, 24, 32, 48, 64):
            yield Layout(n, 0.86)
    elif group == "crowd":
        for n in (8, 10, 12, 16, 20, 24, 28, 32, 40):
            yield Layout(n, 3.32 * math.sin(math.pi / n))
    elif group == "span":
        for pitch in (0.34, 0.44, 0.56, 0.68, 0.86, 1.0, 1.1, 1.16, 1.2, 1.26, 1.30, 1.4, 1.56):
            yield Layout(12, pitch)
    elif group == "transfer":
        for seed in (101, 202, 303, 404, 505):
            for shape in ("jitter", "oval"):
                yield Layout(12, 0.86, seed, shape)
    elif group == "edge":
        for pitch in (1.44, 1.43, 0.37, 0.40):
            yield Layout(12, pitch)
        for n in (36, 38, 39):
            yield Layout(n, 3.32 * math.sin(math.pi / n))
    elif group == "large":
        for n in (16, 32, 64):
            yield Layout(n, 0.86, 909, "jitter")
    elif group == "stress":
        for pitch in (0.56, 1.08, 1.16):
            for shape in ("jitter", "oval"):
                yield Layout(12, pitch, 616, shape)


def evaluate(layout, solver, min_time=1.45, trace=None, rounds=1, feedback=False):
    station = None
    base = layout.geometry()[0]
    for c in ("attention", "baseline"):
        solver.controller = c
        result = dict(
            **asdict(layout),
            controller=c,
            rounds=rounds,
            feedback=feedback,
            min_time=min_time,
            success=False,
            span_m=np.ptp(base, axis=0).round(5).tolist(),
            stage="ik",
        )
        frames = []

        def record(b):
            if round(b.d.time * 100) % 4 == 0:
                frames.append(b.d.qpos.copy())

        try:
            path = plan(layout, solver)
            if station is None:
                station = Relay(layout)
        except MotionError as exc:
            result.update(failure=str(exc))
        else:
            save = trace and c == "attention"
            try:
                station.run(
                    path, record if save else None, min_time, rounds, solver if feedback else None
                )
                result.update(success=True)
            except MotionError as exc:
                result.update(failure=str(exc))
            result.update(
                stage=station.stage,
                verified=station.placed,
                completed=station.completed,
                cycle_errors_m=station.errors,
                lifted=station.lifted,
                seconds=round(station.d.time, 3),
                max_xy_m=station.max_error,
            )
            if save and frames:
                np.savez_compressed(trace, qpos=frames, metadata=json.dumps(result))
        assert solver.ik_fallbacks == 0
        yield result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--suite", choices=["scale", "crowd", "span", "transfer", "stress", "large", "edge"]
    )
    parser.add_argument("--arms", type=int, default=12)
    parser.add_argument("--pitch", type=float, default=0.86)
    parser.add_argument("--shape", choices=["ring", "jitter", "oval"], default="ring")
    parser.add_argument("--seed", type=int, default=101)
    parser.add_argument("--min-time", type=float, default=1.45)
    parser.add_argument("--rounds", type=int, default=1)
    parser.add_argument("--feedback", action="store_true", help="Observe block xy between rounds")
    parser.add_argument("--trace", type=Path)
    args = parser.parse_args()
    if args.suite and args.trace:
        parser.error("Record a single layout at a time.")
    solver = MujocoAdapter(0, scene="002")
    layouts = (
        cases(args.suite) if args.suite else [Layout(args.arms, args.pitch, args.seed, args.shape)]
    )
    for layout in layouts:
        for result in evaluate(
            layout, solver, args.min_time, args.trace, args.rounds, args.feedback
        ):
            print(json.dumps(result, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
