"""CLI and interactive entry point."""

import argparse
import json
import sys
from pathlib import Path

from workshop.robotics.adapter import MujocoAdapter
from workshop.robotics.attention import CONTROLLERS
from workshop.runner import Run
from workshop.scenes import SCENES, SceneNotFoundError, get_scene


def seed_value(value: str) -> int:
    seed = int(value)
    if not 0 <= seed < 2**32:
        raise argparse.ArgumentTypeError("seed must be between 0 and 4294967295")
    return seed


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Mnehmos robotic workshop: seeded tool cleanup, verified in physics."
    )
    parser.add_argument(
        "--scene",
        help="Scene id from the registry (default: 001, the v0.1 wrench rack). "
        "Without it, the interactive viewer opens the scene menu.",
    )
    parser.add_argument("--list-scenes", action="store_true", help="List registered scenes")
    parser.add_argument("--clutter", action="store_true", help="Use the clutter scatter profile")
    parser.add_argument(
        "--seed", type=seed_value, default=7, help="Replayable layout seed (default: 7)"
    )
    parser.add_argument(
        "--headless", action="store_true", help="Run the physical scenario without a window"
    )
    parser.add_argument(
        "--start", action="store_true", help="Start cleanup as soon as the viewer opens"
    )
    parser.add_argument(
        "--speed",
        type=float,
        choices=(0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 10.0),
        default=1.0,
        help="Playback speed; 8 and 10 are for --record exports (a full scene-002 run is ~9 min)",
    )
    parser.add_argument(
        "--report", type=Path, help="JSON run report (default: artifacts/run-SCENE-SEED.json)"
    )
    parser.add_argument(
        "--record", type=Path, help="Headless MP4 export; requires the video extra and OpenGL"
    )
    parser.add_argument("--replay", type=Path, help="Replay the seed from a saved JSON report")
    parser.add_argument(
        "--camera",
        choices=("director", "fixed"),
        default="director",
        help="--record camera: follow the action (default) or keep the establishing view",
    )
    parser.add_argument(
        "--serial",
        action="store_true",
        help="Multi-arm scenes: one arm moving at a time (baseline for the simultaneous run)",
    )
    parser.add_argument(
        "--controller",
        choices=CONTROLLERS,
        help="IK controller (default: baseline, or the replay report's controller)",
    )
    args = parser.parse_args(argv)

    if args.list_scenes:
        for scene in SCENES:
            profiles = ", ".join(scene.profiles)
            print(f"{scene.id}  {scene.title}  [{profiles}]  {scene.blurb}")
        return 0

    try:
        manifest = get_scene(args.scene or "001")
    except SceneNotFoundError as exc:
        parser.error(str(exc))
    if args.clutter and "clutter" not in manifest.profiles:
        parser.error(f"Scene {manifest.id} has no clutter scatter profile.")
    if args.serial and len(manifest.arms) < 2:
        parser.error(f"Scene {manifest.id} has one arm; --serial needs a multi-arm scene.")

    if args.replay:
        try:
            report = json.loads(args.replay.read_text(encoding="utf-8"))
            args.scene = str(report.get("scene", "001"))
            manifest = get_scene(args.scene)
            args.seed = seed_value(str(report["seed"]))
            if args.controller is None:
                args.controller = report.get("controller", "baseline")
                if args.controller not in CONTROLLERS:
                    raise ValueError("Unknown controller in report")
            args.serial = report.get("execution_mode") == "serial"
            if report.get("scatter_profile") == "clutter":
                args.clutter = True
        except (OSError, KeyError, ValueError, SceneNotFoundError) as exc:
            parser.error(f"Cannot replay this report: {exc}")

    controller = args.controller or "baseline"
    scatter = "clutter" if args.clutter else "clear"
    if not args.headless and not args.record:
        from workshop.menu import booth_scene
        from workshop.viewer import Viewer

        # A plain launch opens the scene menu; naming a scene (or asking to start,
        # replay, or clutter) goes straight into it. M returns to the menu either way,
        # and the booth hands back to the menu when its window closes.
        menu_first = args.scene is None and not (args.start or args.clutter)
        adapter = (
            None
            if menu_first
            else MujocoAdapter(args.seed, scene=manifest.id, scatter=scatter, controller=controller)
        )
        start = args.start
        while True:
            action = Viewer(
                adapter, args.report, args.speed, seed=args.seed, controller=controller
            ).show(start)
            adapter = None
            start = False
            if action != "booth":
                return 0
            from workshop.inspect import Inspector

            Inspector(booth_scene().id).show()

    prefix = "" if manifest.id == "001" else f"-{manifest.id}"
    if controller != "baseline":
        prefix += f"-{controller}"
    report_path = args.report or Path("artifacts") / f"run{prefix}-{args.seed}.json"
    adapter = MujocoAdapter(args.seed, scene=manifest.id, scatter=scatter, controller=controller)
    run = Run(adapter, serial=args.serial)
    recorder = None
    if args.record:
        from workshop.recording import Recorder

        args.record.parent.mkdir(parents=True, exist_ok=True)
        recorder = Recorder(run, args.record, args.speed, director=args.camera == "director")
        recorder.still(args.record.with_suffix(".initial.png"))
        recorder.capture(True)
        adapter.on_step = recorder.capture
    try:
        success = run.execute(
            lambda receipt: print(
                f"{receipt.simulation_time:6.1f}s  {receipt.action:10} "
                f"{receipt.subject:28s} {receipt.arm_id}  verified",
                flush=True,
            )
        )
        run.save(report_path)
        if recorder:
            recorder.still(args.record.with_suffix(".final.png"))
        summary = (
            f"{run.status.upper()} | scene {manifest.id} | {scatter} | {controller} | "
            f"seed {args.seed} | "
            f"{adapter.observe(commit=False).stored_count}/{len(manifest.tools)} stored"
        )
        if run.multi_arm:
            summary += (
                f" | {run.mode} | simultaneity {run.simultaneity_ratio():.0%}"
                f" | handoffs {sum(1 for event in run.handoffs if event['stored_at'])}"
                f"/{len(run.handoffs)} stored/staged"
            )
            if adapter.awareness:
                summary += f" | incidents {len(adapter.awareness.incidents)}"
        print(summary)
        if run.error:
            print(run.error, file=sys.stderr)
        print(f"Report: {report_path.resolve()}")
        return 0 if success else 1
    finally:
        adapter.on_step = None
        if recorder:
            recorder.finish()


if __name__ == "__main__":
    raise SystemExit(main())
