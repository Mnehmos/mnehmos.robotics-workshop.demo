"""Measure real OpenGL frame cost, viewer pacing, observation and physics separately."""

import argparse
import cProfile
import ctypes
import hashlib
import io
import json
import platform
import pstats
import sys
import time
from collections import defaultdict
from pathlib import Path
from unittest.mock import patch

import glfw
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import workshop.viewer as viewer_module  # noqa: E402
from workshop.planning.cooperative import CooperativePlanner  # noqa: E402
from workshop.robotics.adapter import MujocoAdapter  # noqa: E402
from workshop.runner import Run, simultaneity  # noqa: E402
from workshop.skills.api import Workshop  # noqa: E402
from workshop.viewer import Viewer  # noqa: E402


def distribution(values):
    return {
        "calls": len(values),
        "mean_ms": round(float(np.mean(values)) * 1000, 3),
        "p50_ms": round(float(np.percentile(values, 50)) * 1000, 3),
        "p95_ms": round(float(np.percentile(values, 95)) * 1000, 3),
        "max_ms": round(float(np.max(values)) * 1000, 3),
    }


def live_run(viewer, adapter, args):
    """Present the real cleanup at 1x: frames shown while physics and both planners run."""
    adapter.reset(args.seed)
    viewer.run = Run(adapter)
    viewer.run.status = "running"
    viewer.speed = 1.0
    adapter.on_step = viewer.on_step
    arm_ids = [arm.id for arm in adapter.manifest.arms]
    planner = CooperativePlanner(Workshop(adapter))
    start_sim = float(adapter.data.time)

    def next_task(arm_id):
        if adapter.data.time - start_sim >= args.live_seconds:
            return None  # let in-flight jobs finish, start no new ones
        return planner.next_task(arm_id) if len(arm_ids) > 1 else None

    presented = []
    draw = viewer.draw

    def counting_draw(force=False):
        previous = viewer.last_frame
        draw(force)
        if viewer.last_frame != previous:
            presented.append(time.perf_counter())

    error = None
    viewer.reanchor()
    wall_start = time.perf_counter()
    with patch.object(viewer, "draw", counting_draw):
        try:
            adapter.run_concurrent(arm_ids, next_task)
        except Exception as exc:  # report the measurement honestly even if the run stops
            error = f"{type(exc).__name__}: {exc}"
    wall = time.perf_counter() - wall_start
    adapter.on_step = None
    simulated = float(adapter.data.time) - start_sim
    live = {
        "simulated_seconds": round(simulated, 2),
        "wall_seconds": round(wall, 2),
        "real_time_factor": round(simulated / wall, 3) if wall else None,
        "presented_fps": round(len(presented) / wall, 2) if wall else None,
        "simultaneity": simultaneity(adapter.motion_intervals()),
        "error": error,
    }
    if len(presented) > 1:
        live["frame_intervals"] = distribution(np.diff(presented))
    return live


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="002")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--visible", action="store_true")
    parser.add_argument(
        "--live-seconds",
        type=float,
        default=20.0,
        help="simulated seconds of the real cleanup to present at 1x (0 skips it)",
    )
    parser.add_argument("--output", type=Path, default=Path("artifacts/viewer-performance.json"))
    args = parser.parse_args()
    started = time.perf_counter()
    adapter = MujocoAdapter(args.seed, scene=args.scene)
    load_seconds = time.perf_counter() - started
    viewer = Viewer(adapter, args.output.parent / "profile-run.json", visible=args.visible)
    times = defaultdict(list)
    result = {
        "scene": args.scene,
        "seed": args.seed,
        "mujoco": mujoco.__version__,
        "python": platform.python_version(),
        "visible": args.visible,
        "load_seconds": round(load_seconds, 3),
        "geometry": {
            "geoms": adapter.model.ngeom,
            "mesh_triangles": int(np.sum(adapter.model.mesh_facenum)),
            "contacts": adapter.data.ncon,
        },
        "source_sha256": {
            str(path): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in (
                Path("src/workshop/viewer.py"),
                Path("src/workshop/display.py"),
                Path("src/workshop/robotics/adapter.py"),
            )
        },
    }

    def timed(name, function):
        def invoke(*a, **kw):
            start = time.perf_counter()
            value = function(*a, **kw)
            times[name].append(time.perf_counter() - start)
            return value

        return invoke

    try:
        # Measure capacity independently of monitor refresh. The pacing section below
        # retains the application's own limiter. GPU work is drained once per frame.
        glfw.swap_interval(0)
        gl_string = ctypes.CFUNCTYPE(ctypes.c_char_p, ctypes.c_uint)(
            glfw.get_proc_address("glGetString")
        )
        gl_finish = ctypes.CFUNCTYPE(None)(glfw.get_proc_address("glFinish"))
        result["opengl"] = {
            "renderer": gl_string(0x1F01).decode(),
            "version": gl_string(0x1F02).decode(),
        }
        result["framebuffer"] = list(glfw.get_framebuffer_size(viewer.window))
        for _ in range(8):
            viewer.draw(True)
        gl_finish()
        with (
            patch.object(mujoco, "mjv_updateScene", timed("scene_update", mujoco.mjv_updateScene)),
            patch.object(mujoco, "mjr_render", timed("render_submit", mujoco.mjr_render)),
            patch.object(viewer_module, "header", timed("header", viewer_module.header)),
            patch.object(viewer_module, "footer", timed("footer", viewer_module.footer)),
            patch.object(viewer_module, "sidebar", timed("sidebar", viewer_module.sidebar)),
            patch.object(viewer, "pixels", timed("pixel_upload", viewer.pixels)),
            patch.object(adapter, "observe", timed("observe", adapter.observe)),
        ):
            for _ in range(args.frames):
                start = time.perf_counter()
                viewer.camera.azimuth += 0.15
                viewer.draw(True)
                gl_finish()
                times["frame"].append(time.perf_counter() - start)
        result["components"] = {name: distribution(samples) for name, samples in times.items()}
        result["uncapped_fps"] = round(1 / np.mean(times["frame"]), 2)

        profile = cProfile.Profile()
        profile.enable()
        for _ in range(25):
            viewer.draw(True)
        profile.disable()
        stream = io.StringIO()
        pstats.Stats(profile, stream=stream).strip_dirs().sort_stats("cumtime").print_stats(18)
        result["frame_profile"] = stream.getvalue()

        # Match the idle scene loop, with continuously moving camera input.
        count = 0
        begin = time.perf_counter()
        frame_at = []
        while time.perf_counter() - begin < args.seconds:
            viewer.camera.azimuth += 0.15
            previous = viewer.last_frame
            viewer.draw()
            if viewer.last_frame != previous:
                count += 1
                frame_at.append(time.perf_counter())
            glfw.wait_events_timeout(0.01)
        result["paced_fps"] = round(count / (time.perf_counter() - begin), 2)
        if len(frame_at) > 1:
            result["paced_intervals"] = distribution(np.diff(frame_at))

        observation = []
        for _ in range(100):
            start = time.perf_counter()
            adapter.observe(commit=False)
            observation.append(time.perf_counter() - start)
        result["observation"] = distribution(observation)
        adapter.on_step = None
        start = time.perf_counter()
        adapter.settle(1.0, notify=False)
        result["one_sim_second_wall_seconds"] = round(time.perf_counter() - start, 4)
        if args.live_seconds > 0:
            result["live_run"] = live_run(viewer, adapter, args)
    finally:
        viewer.close()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(
        json.dumps(
            {
                key: value
                for key, value in result.items()
                if key not in ("frame_profile", "source_sha256")
            },
            indent=2,
        ),
        flush=True,
    )
    print(f"Report: {args.output}", flush=True)


if __name__ == "__main__":
    main()
