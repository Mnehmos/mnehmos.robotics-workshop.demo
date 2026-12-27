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


def timeline(events, end):
    """One entry per video frame: simulated time, caption, rate, camera."""
    rows = []
    camera = None
    for start, stop, text, view, rate in shots(events, end):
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
            rows.append((start + k / n * (stop - start), text, rate, shown))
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
    rows = timeline(events, float(frames[-1, 0]))[first:last:step]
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
    renderer = mujoco.Renderer(model, height, width, max_geom=4000)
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
    feet, heads = model.site("ram_foot").id, model.site("ram_head").id
    for time, text, rate, view in rows:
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
    total = len(timeline(json.loads(str(data["events"])), float(data["frames"][-1, 0])))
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
