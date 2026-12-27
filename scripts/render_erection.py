"""Render a recorded erection run to a captioned MP4.

    uv run python scripts/erect_bay.py --record artifacts/erection.npz
    uv run --extra video python scripts/render_erection.py artifacts/erection.npz out.mp4

Uses several processes; each renders its own stretch of the timeline.
"""

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform == "linux" else "")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import imageio_ffmpeg  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from workshop.robotics.erection import build_erection  # noqa: E402
from workshop.robotics.first_bay import compile_first_bay  # noqa: E402

FPS = 30
JOINTS = 26
# Time compression for each kind of job.
RATE = {"Stand": 7.0, "Set": 7.0, "Lift": 4.0, "beam": 14.0, "First": 1.0}
VIEWS = {
    # lookat, distance, azimuth, elevation
    "wide": ((0.0, 6.3, 0.9), 23.0, 52.0, -20.0),
    "wide_r": ((0.0, 6.3, 0.9), 23.0, 128.0, -20.0),
    "frame": ((0.0, 3.0, 2.1), 18.0, 62.0, -13.0),
    "frame_r": ((0.0, 3.0, 2.1), 18.0, 118.0, -13.0),
    "roof": ((0.0, 4.6, 2.4), 22.0, 56.0, -24.0),
    "hero": ((0.0, 3.0, 2.6), 21.5, 65.0, -11.0),
}

# With the robot on site the frames go up quicker on screen, and the camera follows the robot.
ROBOT_VIEWS = {
    "equip": ((-14.2, 2.3, 1.9), 11.0, 128.0, -12.0),
    "takes": ((-10.4, 3.0, 3.7), 20.0, 66.0, -12.0),
    "sets": ((-5.0, 2.6, 4.2), 20.5, 50.0, -15.0),
    "hangs": ((-14.2, 2.3, 1.9), 11.0, 128.0, -12.0),
    "both": ((-4.5, 3.0, 2.4), 27.0, 62.0, -12.0),
}
VIEW_OF = {"returns": "takes", "backs": "takes", "swaps": "sets"}


def bolting_view(beam):
    """Close on the near end of a left roof beam, given its row from the eave."""
    x, _, z = build_erection()[1][f"beam_l{beam}"].goal
    return ((float(x), 0.12, float(z) + 0.14), 1.5, 132.0, -14.0)


def robot_timeline(events, end):
    """Frames in brief, then the roof, captioned with what each machine is doing."""
    start = next(e["time"] for e in events if e["text"].startswith("Robot"))
    before = [e for e in events if e["time"] < start]
    rows = [(t, text, "", rate, view) for t, text, _, rate, view in timeline(before, start, 2.0)]
    camera, seen = rows[-1][4] if rows else None, 0
    jobs = [e for e in events if e["text"].startswith(("Robot", "First"))]
    # Follow it back to the stands once its beam is bolted and the hands are off.
    done = {e["bolted"]: e["time"] for e in events if "bolted" in e}
    jobs += [
        {"time": t + 8.0, "text": "Robot returns for its next beam"}
        for name, t in done.items()
        if name.startswith("beam_l") and name.endswith("_b") and t + 8.0 < end
    ]
    jobs.sort(key=lambda e: e["time"])
    last = [job for job in jobs if job["text"].startswith("Robot returns")][-1:]
    for job in last:
        job["text"] = "Robot backs out"
    for i, job in enumerate(jobs):
        stop = jobs[i + 1]["time"] if i + 1 < len(jobs) else end
        words = job["text"].split()
        action = "equip" if "belts" in job["text"] and words[1] == "takes" else words[1]
        final = words[0] == "First"
        seen += action == "takes"
        rate = 1.0 if final else 4.0 if seen < 2 else 9.0
        if action == "drives":
            row = 0 if "eave" in job["text"] else int(words[-1])
            look, rate = bolting_view(row), rate / 2
        else:
            look = ROBOT_VIEWS["both" if final else VIEW_OF.get(action, action)]
        target = np.array([*look[0], *look[1:]])
        begin = target if camera is None else camera
        n = max(1, round((stop - job["time"]) / rate * FPS))
        for k in range(n):
            s = min(1.0, k / (2.0 * FPS))
            s = s * s * (3 - 2 * s)
            camera = begin + s * (target - begin)
            time = job["time"] + k / n * (stop - job["time"])
            crane = [
                e["text"]
                for e in events
                if start <= e["time"] <= time
                and "bolted" not in e
                and not e["text"].startswith(("Robot", "First"))
            ]
            doing = crane[-1].removeprefix("Crane ") if crane and not final else ""
            note = f"Crane: {doing[0].lower()}{doing[1:]}" if doing else ""
            rows.append((time, job["text"], note, rate, camera))
    return rows


def film(events, end):
    if any(e["text"].startswith("Robot") for e in events):
        return robot_timeline(events, end)
    return timeline(events, end)


def shots(events, end):
    """Split the run into jobs with a caption, camera, and speed."""
    jobs = [e for e in events if "bolted" not in e]
    out = []
    for i, job in enumerate(jobs):
        stop = jobs[i + 1]["time"] if i + 1 < len(jobs) else end
        text = job["text"]
        word = text.split()[0]
        beam = "beam" in text
        rate = RATE["beam" if beam else word]
        right = "right" in text
        if word == "First":
            view = "hero"
        elif beam:
            view = "roof"
        elif word == "Lift":
            view = "frame"
        else:
            view = "wide_r" if right else "wide"
        out.append((job["time"], stop, text, view, rate))
    return out


def timeline(events, end, hurry=1.0):
    """One entry per video frame: simulated time, caption, note, rate, camera."""
    rows = []
    camera = None
    for start, stop, text, view, rate in shots(events, end):
        rate *= hurry
        n = max(1, round((stop - start) / rate * FPS))
        target = np.array([*VIEWS[view][0], *VIEWS[view][1:]])
        begin = target if camera is None else camera
        for k in range(n):
            s = min(1.0, k / (1.6 * FPS))
            s = s * s * (3 - 2 * s)
            camera = begin + s * (target - begin)
            shown = camera.copy()
            if view == "hero":
                shown[4] += 40 * (0.5 - 0.5 * math.cos(math.pi * k / n)) * s
            rows.append((start + k / n * (stop - start), text, "", rate, shown))
        camera = shown
    return rows


def _connector(scene, a, b, radius, rgba):
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom, mujoco.mjtGeom.mjGEOM_CYLINDER, np.zeros(3), np.zeros(3), np.zeros(9), rgba
    )
    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CYLINDER, radius, a, b)
    scene.ngeom += 1


def _font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    try:
        return ImageFont.truetype(name, size)
    except OSError:
        return ImageFont.load_default(size)


def render_chunk(recording, first, last, path, size, step):
    data = np.load(recording, allow_pickle=False)
    frames, events = data["frames"], json.loads(str(data["events"]))
    rows = film(events, float(frames[-1, 0]))[first:last:step]
    if any(e["text"].startswith("Robot") for e in events):
        model = compile_first_bay()
    else:
        model = mujoco.MjModel.from_xml_string(build_erection()[0])
    state = mujoco.MjData(model)
    width, height = size
    bolts = {}
    for i in range(model.ngeom):
        name = model.geom(i).name
        if name.startswith("bolt_"):
            bolts.setdefault(name[5:].rsplit("_", 1)[0], []).append(i)
            model.geom_group[i] = 4
    done = [(e["time"], e["bolted"]) for e in events if "bolted" in e]
    renderer = mujoco.Renderer(model, height, width, max_geom=8000)
    camera = mujoco.MjvCamera()
    big, small = _font(round(height * 0.036), True), _font(round(height * 0.024))
    writer = subprocess.Popen(
        [
            imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo",
            "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", str(FPS), "-i", "-",
            "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p",
            str(path),
        ],
        stdin=subprocess.PIPE,
    )  # fmt: skip
    feet, heads = model.site("crane_ram_foot").id, model.site("crane_ram_head").id
    for time, text, extra, rate, view in rows:
        index = min(np.searchsorted(frames[:, 0], time), len(frames) - 1)
        state.qpos[:] = frames[index, 1:]
        mujoco.mj_kinematics(model, state)
        mujoco.mj_camlight(model, state)
        fitted = [name for t, name in done if t <= time]
        for name in fitted:
            for geom in bolts.get(name, ()):
                model.geom_group[geom] = 0
        camera.lookat[:] = view[:3]
        camera.distance, camera.azimuth, camera.elevation = view[3:]
        renderer.update_scene(state, camera)
        side = state.site_xmat[feet].reshape(3, 3)[:, 1]
        for s in (-0.17, 0.17):
            a, b = state.site_xpos[feet] + s * side, state.site_xpos[heads] + s * side
            _connector(renderer.scene, a, a + 0.55 * (b - a), 0.085, (0.13, 0.14, 0.16, 1))
            _connector(renderer.scene, a, b, 0.05, (0.85, 0.87, 0.9, 1))
        image = Image.fromarray(renderer.render())
        draw = ImageDraw.Draw(image, "RGBA")
        band = round(height * 0.115)
        draw.rectangle((0, height - band, width, height), fill=(12, 14, 18, 190))
        x, y = round(width * 0.025), height - band
        draw.text((x, y + band * 0.13), text, font=big, fill=(255, 255, 255))
        note = f"{len(fitted)} of {JOINTS} joints bolted   |   shown at {rate:g}x speed"
        note += f"   |   {extra}" if extra else ""
        draw.text((x, y + band * 0.58), note, font=small, fill=(205, 212, 222))
        writer.stdin.write(np.asarray(image).tobytes())
    writer.stdin.close()
    if writer.wait():
        raise RuntimeError("ffmpeg failed")
    renderer.close()
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--size", type=int, nargs=2, default=(1280, 720))
    parser.add_argument("--workers", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--stills", type=int, help="save this many sample PNGs instead")
    args = parser.parse_args()
    data = np.load(args.recording, allow_pickle=False)
    total = len(film(json.loads(str(data["events"])), float(data["frames"][-1, 0])))
    print(f"{total} frames, {total / FPS:.0f} s")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as folder:
        step = max(1, total // args.stills) if args.stills else 1
        count = args.workers
        edges = [round(total * i / count / step) * step for i in range(count)] + [total]
        jobs = [
            (args.recording, a, b, Path(folder) / f"{i:02d}.mp4", tuple(args.size), step)
            for i, (a, b) in enumerate(zip(edges, edges[1:]))
            if b > a
        ]
        with ProcessPoolExecutor(count) as pool:
            parts = list(pool.map(render_chunk, *zip(*jobs)))
        listing = Path(folder) / "parts.txt"
        listing.write_text("".join(f"file '{p.as_posix()}'\n" for p in parts))
        subprocess.run(
            [
                imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "concat",
                "-safe", "0", "-i", str(listing), "-c", "copy", "-movflags", "+faststart",
                str(args.output),
            ],
            check=True,
        )  # fmt: skip
    print(args.output)


if __name__ == "__main__":
    main()
