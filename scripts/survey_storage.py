"""Isolated storage survey: store each catalog tool alone from its seeded spawn pose.

After a fresh reset (deployable arms deployed), each tool is stored by its storing arm. A
tool spawned where only the other arm reaches goes through the handoff pad: the other arm
picks and stages it, the storing arm collects and stores it. Failures are recorded
honestly, never retried. Workers run in parallel subprocesses.
"""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.robotics.adapter import MujocoAdapter  # noqa: E402
from workshop.scenes import get_scene  # noqa: E402
from workshop.skills.api import Workshop  # noqa: E402


def survey(scene_id: str, seed: int, tool_ids: list[str]) -> None:
    adapter = MujocoAdapter(seed, scene=scene_id)
    for tool_id in tool_ids:
        adapter.reset(seed)
        workshop = Workshop(adapter)
        spec = adapter.manifest.tool(tool_id)
        arm_id = adapter.owning_arm_id(tool_id)
        record = {
            "tool": tool_id,
            "kind": spec.kind.value,
            "arm": arm_id,
            "holder": spec.home_holder,
            "handoff": False,
        }
        stage = "start"
        started = time.perf_counter()
        try:
            for arm in adapter.manifest.arms:
                if arm.deployable:
                    stage = f"deploy {arm.id}"
                    workshop.deploy_arm(arm.id)
            if not adapter.can_pick(tool_id, arm_id) and adapter.manifest.pad is not None:
                other = next(arm.id for arm in adapter.manifest.arms if arm.id != arm_id)
                spot = adapter.manifest.pad.spots[0].id
                record["handoff"] = True
                stage = "handoff pick"
                adapter.run_task(workshop.pick_task(tool_id, other))
                stage = "stage"
                adapter.run_task(workshop.stage_task(tool_id, spot))
            stage = "pick"
            adapter.run_task(workshop.pick_task(tool_id, arm_id))
            stage = "place"
            adapter.run_task(workshop.place_task(tool_id, spec.home_holder))
            stage = "settle"
            adapter.settle(1.0, notify=False)
            record["ok"] = adapter.verify_tool_location(tool_id)
            record["stage"] = "done" if record["ok"] else "unstable after settle"
        except Exception as exc:  # every failure is part of the survey result
            record.update(ok=False, stage=stage, error=f"{type(exc).__name__}: {exc}"[:240])
        record["wall_seconds"] = round(time.perf_counter() - started, 1)
        print(json.dumps(record), flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="002")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--tools", help="Comma-separated tool ids (worker mode)")
    args = parser.parse_args()
    if args.tools:
        survey(args.scene, args.seed, args.tools.split(","))
        return 0

    manifest = get_scene(args.scene)
    tools = [tool.id for tool in manifest.tools]
    groups = [tools[i :: args.workers] for i in range(args.workers) if tools[i :: args.workers]]
    started = time.perf_counter()
    workers = [
        subprocess.Popen(
            [
                sys.executable,
                __file__,
                "--scene",
                args.scene,
                "--seed",
                str(args.seed),
                "--tools",
                ",".join(group),
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        for group in groups
    ]
    records = []
    for worker in workers:
        output, _ = worker.communicate()
        for line in output.splitlines():
            if line.startswith("{"):
                records.append(json.loads(line))
            elif line.strip():
                print(f"worker: {line}", file=sys.stderr)
    order = {tool: index for index, tool in enumerate(tools)}
    records.sort(key=lambda record: order[record["tool"]])
    stored = sum(record["ok"] for record in records)
    for record in sorted(records, key=lambda record: (record["ok"], record["arm"], record["tool"])):
        status = "OK  " if record["ok"] else "FAIL"
        route = "via pad" if record["handoff"] else "direct "
        print(
            f"{status} {record['arm']} {route} {record['kind']:13s} {record['tool']:28s} -> "
            f"{record['holder']:27s} {record['stage']:12s} {record['wall_seconds']:5.1f}s "
            f"{record.get('error', '')[:110]}"
        )
    output_path = Path("artifacts") / f"survey-{args.scene}-{args.seed}.json"
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(records, indent=1) + "\n", encoding="utf-8")
    handoffs = sum(record["handoff"] for record in records)
    print(
        f"{stored}/{len(tools)} stored in isolation ({handoffs} via the handoff pad) | "
        f"scene {args.scene} | seed {args.seed} | "
        f"{time.perf_counter() - started:.0f}s | {output_path}"
    )
    return 0 if stored == len(tools) else 1


if __name__ == "__main__":
    raise SystemExit(main())
