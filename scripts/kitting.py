"""Run asynchronous tool kitting and emit a JSON record per trial."""

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.robotics.adapter import MotionError, MujocoAdapter
from workshop.robotics.kitting import Shop
from workshop.robotics.relay import Layout


def trial(
    layout,
    controller,
    fixture,
    offline,
    retire,
    trace=None,
    learned=False,
    batch=False,
    prefer_own=False,
):
    solver = MujocoAdapter(0, scene="002", controller=controller)
    shop = Shop(layout, solver, fixture)
    if batch:
        for job in shop.jobs:
            job.release = 100
    frames = []

    def record(a):
        if a.t % 4 == 0:
            frames.append(a.d.qpos.copy())

    weights = (
        np.array(
            json.loads((Path(__file__).resolve().parents[1] / "docs/dispatch.json").read_text())
        )
        if learned
        else None
    )
    error = None
    try:
        placed = shop.run(offline, retire, record if trace else None, weights, prefer_own)
    except MotionError as exc:
        error = str(exc)
        placed = [j for j in sorted(shop.completed) if shop.verify(j)]
    kits = sum(2 * i in placed and 2 * i + 1 in placed for i in range(layout.n))
    report = dict(
        **asdict(layout),
        learned=learned,
        batch=batch,
        prefer_own=prefer_own,
        decisions=shop.decisions,
        controller=controller,
        fixture=fixture,
        offline=offline,
        retire=retire,
        span_m=np.ptp(shop.base, axis=0).tolist(),
        time_s=round(shop.d.time, 3),
        peak=shop.peak,
        verified=placed,
        kits=kits,
        grips=shop.grips,
        lifts=shop.lifts,
        by_arm=shop.counts,
        success=error is None and kits == layout.n,
        error=error,
        orders=[[j.tool.id, j.release] for j in shop.jobs],
        events=shop.events,
    )
    if trace:
        np.savez_compressed(trace, qpos=frames, metadata=json.dumps(report))
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--arms", type=int, default=12)
    p.add_argument("--pitch", type=float, default=0.78)
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--shape", default="ring")
    p.add_argument("--controller", choices=["attention", "baseline"], default="attention")
    p.add_argument("--fixture", action="store_true")
    p.add_argument("--offline", nargs="*", type=int, default=[])
    p.add_argument("--retire", type=int)
    p.add_argument("--batch", action="store_true")
    rule = p.add_mutually_exclusive_group()
    rule.add_argument("--learned", action="store_true")
    rule.add_argument("--prefer-own", action="store_true")
    p.add_argument("--trace", type=Path)
    a = p.parse_args()
    if any(i < 0 or i >= a.arms for i in a.offline + ([] if a.retire is None else [a.retire])):
        p.error("invalid arm")
    print(
        json.dumps(
            trial(
                Layout(a.arms, a.pitch, a.seed, a.shape),
                a.controller,
                a.fixture,
                a.offline,
                a.retire,
                a.trace,
                a.learned,
                a.batch,
                a.prefer_own,
            )
        )
    )
