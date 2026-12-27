"""Run the dual-body tool-belt robot: watch it, check it headless, or record a video.

uv run python scripts/run_dual_body.py                      # interactive viewer
uv run python scripts/run_dual_body.py --headless --seeds 0 1 2
uv run --extra video python scripts/run_dual_body.py --record artifacts/dual-body.mp4
"""

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import mujoco
import numpy as np

from workshop.robotics.dual_body import SCALE, SEATS_M
from workshop.robotics.dual_body_control import DualBodyError, DualBodyRobot

SIZE = (720, 1280)
# (lookat, distance, azimuth, elevation) for each stage, in the design units of dual_body.py.
SHOTS = {
    "Ready": ((-0.9, 0, 0.75), 4.8, 140, -9),
    "A reach": ((-0.75, 0, 0.75), 4.9, 140, -9),
    "The forklift drives with": ((-0.65, 0, 0.85), 5.0, 128, -9),
    "The beam goes back": ((0.20, 0, 0.95), 3.9, 150, -7),
    "Each body": ((0.25, 1.0, 1.10), 1.75, 158, -9),
    "Four hands and": ((0.25, 0, 1.10), 3.7, 150, -6),
    "Hands go": ((0.25, -1.0, 1.10), 1.75, 200, -9),
    "Same wrists": ((0.15, 1.0, 1.10), 1.85, 135, -9),
    "Drivers run": ((0.25, 0, 1.10), 3.5, 165, -6),
    "Every tool": ((0.25, 0, 1.05), 3.7, 200, -7),
    "Register": ((2.1, 0, 2.78), 4.7, 140, -24),
    "Reach for loose": ((2.05, 1.125, 2.68), 0.92, 234, -22),
    "Pinch": ((2, 1.125, 2.62), 0.31, 240, -33),
    "Lift bolts": ((2, 1.125, 2.64), 0.38, 240, -30),
    "Open and": ((2, 1.125, 2.64), 0.38, 240, -30),
    "Reacquire": ((2, 1.125, 2.64), 0.38, 240, -30),
    "Roll": ((2, 1.125, 2.66), 0.25, 258, -12),
    "Carry bolts": ((2.065, 1.125, 2.635), 0.43, 232, -29),
    "Insert": ((2.125, 1.125, 2.605), 0.27, 246, -12),
    "Withdraw and": ((2.125, 1.125, 2.605), 0.27, 246, -12),
    "Clear the plate": ((2.1, 0, 2.785), 4.8, 151, -16),
    # Setting a roof beam.
    "Slide hardware": ((2.22, -1.125, 2.63), 0.62, 90, -14),
    "Drive eave": ((2.22, -1.125, 2.63), 0.46, 90, -9),
    "Release after": ((2.1, 0, 2.85), 4.2, 142, -15),
    "The forklift drives up": ((-0.5, 0, 0.9), 5.4, 128, -9),
    "Four hands take": ((0.20, 0, 1.05), 3.8, 118, -8),
    "The shuttle": ((0.5, 1.2, 0.95), 6.4, 126, -28),
    "The boom lifts": ((0.8, 0, 1.9), 8.6, 112, -5),
    "It drives in": ((2.6, 0, 2.1), 8.8, 105, -5),
    "The boom reaches": ((4.6, 0, 2.7), 6.2, 118, -10),
    "The beam goes down": ((4.9, 0, 3.0), 4.2, 135, -14),
    "It backs out": ((1.6, 0, 1.8), 9.0, 75, -7),
}


def shot(stage: str) -> np.ndarray:
    look, distance, azimuth, elevation = next(v for k, v in SHOTS.items() if stage.startswith(k))
    return np.array([*(SCALE * x for x in look), SCALE * distance, azimuth, elevation], dtype=float)


def camera_at(view: np.ndarray) -> mujoco.MjvCamera:
    camera = mujoco.MjvCamera()
    camera.lookat[:] = view[:3]
    camera.distance, camera.azimuth, camera.elevation = view[3:]
    return camera


class Film:
    """Write simulation frames to MP4, easing between shots."""

    def __init__(self, robot: DualBodyRobot, path: Path, speed: float, fps: int = 30):
        import imageio.v2 as imageio

        from workshop.display import font, visual_options

        path.parent.mkdir(parents=True, exist_ok=True)
        self.robot, self.interval, self.speed = robot, speed / fps, speed
        self.font, self.options = font, visual_options()
        self.renderer = mujoco.Renderer(robot.model, *SIZE)
        self.writer = imageio.get_writer(
            path,
            fps=fps,
            codec="libx264",
            quality=7,
            macro_block_size=None,
            ffmpeg_log_level="error",
        )
        self.view, self.next = shot(robot.stage), 0.0
        self.captions: dict[str, np.ndarray] = {}

    def caption(self, text: str) -> np.ndarray:
        if text not in self.captions:
            from PIL import Image, ImageDraw

            strip = Image.new("RGB", (SIZE[1], 64), "#0d1720")
            draw = ImageDraw.Draw(strip)
            draw.text((28, 18), text, font=self.font(24, True), fill="#e5eef1")
            note = f"MuJoCo, {self.speed:g}x speed, seed {self.robot.seed}"
            width = draw.textlength(note, font=self.font(16))
            draw.text((SIZE[1] - 28 - width, 23), note, font=self.font(16), fill="#92a7b4")
            self.captions[text] = np.asarray(strip)
        return self.captions[text]

    def __call__(self) -> None:
        if self.robot.data.time < self.next:
            return
        self.next = self.robot.data.time + self.interval
        self.view += (shot(self.robot.stage) - self.view) * 0.045
        self.renderer.update_scene(self.robot.data, camera_at(self.view), self.options)
        frame = self.renderer.render().copy()
        frame[-64:] = self.caption(self.robot.stage)
        self.writer.append_data(frame)

    def close(self) -> None:
        self.writer.close()
        self.renderer.close()


def attempt(robot: DualBodyRobot, seat: int | None = None) -> dict:
    started, error = time.perf_counter(), None
    try:
        if robot.erect or robot.manual:
            robot.demonstrate_roof(0)
        elif robot.bay:
            robot.demonstrate_bay()
        elif seat is None:
            robot.demonstrate()
        else:
            robot.demonstrate_roof(seat)
    except DualBodyError as exc:
        error = str(exc)
    return {
        "seed": robot.seed,
        "success": error is None,
        "error": error,
        "simulated_seconds": round(float(robot.data.time), 2),
        "wall_seconds": round(time.perf_counter() - started, 1),
        "receipts": list(robot.receipts),
    }


def watch(robot: DualBodyRobot, seat: int | None) -> dict:
    import mujoco.viewer

    with mujoco.viewer.launch_passive(robot.model, robot.data) as window:
        window.opt.geomgroup[3] = 0
        view = shot("Ready")
        window.cam.lookat[:] = view[:3]
        window.cam.distance, window.cam.azimuth, window.cam.elevation = view[3:]
        clock = [time.perf_counter(), 0]

        def sync() -> None:
            clock[1] += 1
            if clock[1] % 8:
                return
            if not window.is_running():
                raise DualBodyError("The viewer was closed.")
            window.sync()
            clock[0] += 8 * robot.model.opt.timestep
            delay = clock[0] - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                clock[0] = time.perf_counter()  # planning pauses are not caught up

        robot.on_step = sync
        result = attempt(robot, seat)
        robot.on_step = None
        while window.is_running():
            time.sleep(0.05)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seeds", type=int, nargs="+", default=[0])
    parser.add_argument("--headless", action="store_true", help="Run without a window")
    parser.add_argument("--record", type=Path, help="Write an MP4 of the first seed")
    parser.add_argument("--speed", type=float, default=2.0, help="Video speed (default 2)")
    parser.add_argument("--report", type=Path, default=Path("artifacts/dual-body.json"))
    jobs = parser.add_mutually_exclusive_group()
    jobs.add_argument(
        "--erect",
        action="store_true",
        help="Lift steel and insert loose bolts with opposing fingers",
    )
    jobs.add_argument("--guided", action="store_true", help="Legacy tray and spindle experiment")
    jobs.add_argument("--bay", action="store_true", help="Load and set all four roof beams")
    jobs.add_argument(
        "--roof",
        type=int,
        choices=range(len(SEATS_M)),
        help="Set a roof beam on this seat instead (0 is the eave, 3 is by the ridge)",
    )
    parser.add_argument(
        "--miss-first", action="store_true", help="Disable the left pinch on attempt one"
    )
    args = parser.parse_args()
    if args.miss_first and not args.erect:
        parser.error("--miss-first requires --erect")
    job = (
        "manual"
        if args.erect
        else "erect"
        if args.guided
        else "bay"
        if args.bay
        else ("bench" if args.roof is None else "roof")
    )

    def build(seed):
        robot = DualBodyRobot(seed, job)
        robot.miss_first = args.miss_first
        return robot

    results = []
    if args.record:
        robot = build(args.seeds[0])
        robot.on_step = film = Film(robot, args.record, args.speed)
        try:
            results.append(attempt(robot, args.roof))
        finally:
            film.close()
    elif args.headless:
        for seed in args.seeds:
            results.append(attempt(build(seed), args.roof))
    else:
        results.append(watch(build(args.seeds[0]), args.roof))
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    for result in results:
        outcome = "PASS" if result["success"] else f"FAIL: {result['error']}"
        print(f"seed {result['seed']}: {outcome} ({result['simulated_seconds']} s simulated)")
    print(f"Report: {args.report}")
    return 0 if all(result["success"] for result in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
