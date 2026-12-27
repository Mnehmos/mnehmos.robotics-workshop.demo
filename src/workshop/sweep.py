"""Checkpointed, comparable reliability evidence; never infer success from a receipt."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

from workshop.robotics.adapter import MujocoAdapter
from workshop.runner import Run


def summarize(seeds, outcomes, mode):
    counts = Counter()
    for item in outcomes:
        counts.update(item["incidents_by_class"])
    completed = len(outcomes)
    return {
        "schema_version": 1,
        "scene": "002",
        "scatter_profile": "clear",
        "execution_mode": mode,
        "seeds": list(seeds),
        "completed": completed,
        "total": len(seeds),
        "passed": sum(item["success"] for item in outcomes),
        "success_rate": sum(item["success"] for item in outcomes) / completed
        if completed
        else None,
        "median_simultaneity": median(item["simultaneity"] for item in outcomes)
        if outcomes
        else None,
        "median_simulation_seconds": median(item["simulation_seconds"] for item in outcomes)
        if outcomes
        else None,
        "incidents_by_class": dict(sorted(counts.items())),
        "outcomes": outcomes,
    }


def compare(current, previous):
    compatible = all(
        current.get(key) == previous.get(key) for key in ("scene", "scatter_profile", "seeds")
    )
    kinds = current["incidents_by_class"].keys() | previous["incidents_by_class"].keys()
    result = {
        "same_seed_set_and_scene": compatible,
        "incident_deltas": {
            kind: current["incidents_by_class"].get(kind, 0)
            - previous["incidents_by_class"].get(kind, 0)
            for kind in sorted(kinds)
        },
    }
    for key in ("success_rate", "median_simultaneity"):
        a, b = current.get(key), previous.get(key)
        result[key + "_delta"] = a - b if a is not None and b is not None else None
    old = {item["seed"]: item for item in previous["outcomes"]}
    ratios = [
        item["simulation_seconds"] / old[item["seed"]]["simulation_seconds"]
        for item in current["outcomes"]
        if item["seed"] in old
        and item["success"]
        and old[item["seed"]]["success"]
        and old[item["seed"]]["simulation_seconds"] > 0
    ]
    result["paired_successful_seeds"] = len(ratios)
    result["median_paired_time_ratio"] = median(ratios) if compatible and ratios else None
    return result


def save_summary(path, summary):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def sweep(seeds, output: Path, *, serial=False, previous=None, policy=None):
    seeds = list(seeds)
    if not seeds or len(set(seeds)) != len(seeds) or any(not 0 <= s < 2**32 for s in seeds):
        raise ValueError("Declare a nonempty set of distinct unsigned 32-bit seeds")
    mode = "serial" if serial else "simultaneous"
    outcomes = []
    summary = summarize(seeds, outcomes, mode)
    save_summary(output, summary)
    adapter = MujocoAdapter(seeds[0], scene="002", policy=policy)
    for index, seed in enumerate(seeds):
        if index:
            adapter.reset(seed)
        run = Run(adapter, serial=serial)
        run.execute()
        path = output.parent / f"{output.stem}-runs" / f"{mode}-{seed}.json"
        run.save(path)
        report = run.report()
        outcomes.append(
            {
                "seed": seed,
                "success": report["success"],
                "outcome": report["status"],
                "stored": adapter.observe(commit=False).stored_count,
                "simultaneity": report["simultaneity"],
                "handoffs": sum(event["stored_at"] is not None for event in run.handoffs),
                "simulation_seconds": float(adapter.data.time),
                "wall_seconds": report["wall_seconds"],
                "incidents_by_class": dict(Counter(i["kind"] for i in report["incidents"])),
                "incidents": report["incidents"],
                "error": run.error,
                "report": str(path.relative_to(output.parent)),
                "replay": report["replay"],
            }
        )
        summary = summarize(seeds, outcomes, mode)
        if previous:
            summary["comparison"] = compare(summary, previous)
        save_summary(output, summary)
        print(
            json.dumps(
                {key: value for key, value in outcomes[-1].items() if key not in {"incidents"}}
            ),
            flush=True,
        )
    return summary
