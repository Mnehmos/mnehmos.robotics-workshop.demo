"""Render a recorded erection run to a captioned MP4.

    uv run python scripts/erect_bay.py --record artifacts/erection.npz
    uv run --extra video python scripts/render_erection.py artifacts/erection.npz out.mp4
    uv run --extra video python scripts/render_erection.py artifacts/e.npz out.mp4 --part bracing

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

from workshop.robotics.brace_rods import ROBOT_RODS  # noqa: E402
from workshop.robotics.erection import IN, ROD_RADIUS, build_erection, build_rods, top  # noqa: E402
from workshop.robotics.first_bay import compile_first_bay  # noqa: E402

FPS = 30
JOINTS = 26
# Time compression for each kind of job.
RATE = {
    "Stand": 7.0, "Set": 7.0, "Lift": 4.0, "beam": 14.0, "First": 1.0, "Fit": 1.0, "Tighten": 1.0,
}  # fmt: skip
SWAY = {
    "braced": "With the rods",
    "unbraced": "Without the rods",
}
SWAY_RATE = 0.25
ROD_COLOR = (1.0, 0.55, 0.05, 1)
ROD_DRAWN = 2.5  # a 3/4 in rod is about one pixel wide from here, so films draw it thicker
SWAY_VIEW = ((-2.6, 2.0, 2.5), 19.0, 30.0, -8.0)
SWAY_TEXT = "Same 5 kN push on the left eave, with and without the rods"
SWAY_NOTE = (
    "Test copy: column nuts off, roof beams free to pivot   |   "
    f"shown at {SWAY_RATE:g}x speed, rods drawn thicker"
)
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
    "fetch": ((-10.6, 2.4, 2.2), 10.5, 50.0, -10.0),
    "wall": ((-7.6, 2.4, 2.4), 13.0, 50.0, -10.0),
    "tighten": ((-6.6, 2.3, 3.2), 6.0, 180.0, -6.0),  # from inside the building
    "socket": ((-6.4, 0.45, 3.6), 2.4, 285.0, -8.0),
    "both": ((-4.5, 3.0, 2.4), 27.0, 62.0, -12.0),
}
BRACE_VIEWS = {
    "the left wall": ((-4.8, 2.3, 2.5), 13.5, 38.0, -9.0),
    "the right wall": ((4.8, 2.3, 2.5), 13.5, 142.0, -9.0),
    "the left roof slope": ((-3.0, 2.3, 4.6), 14.5, 52.0, -38.0),
    "the right roof slope": ((3.0, 2.3, 4.6), 14.5, 128.0, -38.0),
}
VIEW_OF = {"returns": "takes", "backs": "takes", "swaps": "sets"}


# What the robot does with a bracing rod: camera and speed.
ROD_JOBS = {
    "waits": ("fetch", 12.0),
    "picks": ("fetch", 4.0),
    "hangs": ("wall", 6.0),
    "returns": ("fetch", 9.0),
    "swaps": ("equip", 9.0),
    "tightens": ("tighten", 2.0),
    "turns": ("socket", 1.5),
}
OWN_CAPTION = ("Robot", "First", "Fit", "Tighten")


def brace_view(text):
    return BRACE_VIEWS[text.split("rods in ")[1]]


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
    jobs = [e for e in events if e["text"].startswith(OWN_CAPTION)]
    # Follow it back to the stands once its beam is bolted and the hands are off.
    done = {e["bolted"]: e["time"] for e in events if "bolted" in e}
    jobs += [
        {"time": t + 8.0, "text": "Robot returns for its next beam"}
        for name, t in done.items()
        if name.startswith("beam_l") and name.endswith("_b") and t + 8.0 < end
    ]
    # A close look at one take-up while its driver turns it, then back for the rest.
    tight = next((e["time"] for e in events if e.get("fitted") in ROBOT_RODS), None)
    if tight and any("tightens" in e["text"] for e in jobs):
        jobs.append({"time": tight - 10.0, "text": "Robot turns each rod's tightener to 5 kN"})
    jobs.sort(key=lambda e: e["time"])
    last = [job for job in jobs if job["text"].startswith("Robot returns")][-1:]
    for job in last:
        job["text"] = "Robot backs out"
    bracing_from = next((e["time"] for e in jobs if "hooks from" in e["text"]), end)
    for i, job in enumerate(jobs):
        stop = jobs[i + 1]["time"] if i + 1 < len(jobs) else end
        words = job["text"].split()
        action = "equip" if "belts" in job["text"] and words[1] == "takes" else words[1]
        final = words[0] == "First"
        rods = words[0] in ("Fit", "Tighten")
        seen += action == "takes"
        alone = False  # the crane has nothing to do
        rate = 1.0 if final else 4.0 if seen < 2 else 9.0
        if action == "drives":
            row = 0 if "eave" in job["text"] else int(words[-1])
            look, rate = bolting_view(row), rate / 2
        elif rods:
            look, rate = brace_view(job["text"]), RATE[words[0]]
        elif job["time"] >= bracing_from and not final:
            view, rate = ROD_JOBS.get(action, ("equip", 9.0))
            if "rod" not in job["text"] and "swaps" not in job["text"]:
                view, rate = "equip", 9.0
            look, alone = ROBOT_VIEWS[view], action not in ("waits", "returns")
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
                and "fitted" not in e
                and not e["text"].startswith(OWN_CAPTION)
            ]
            doing = (
                crane[-1].removeprefix("Crane ") if crane and not (final or rods or alone) else ""
            )
            note = f"Crane: {doing[0].lower()}{doing[1:]}" if doing else ""
            rows.append((time, job["text"], note, rate, camera))
    return rows


def film(events, end):
    if any(e["text"].startswith("Robot") for e in events):
        return robot_timeline(events, end)
    return timeline(events, end)


def bracing(rows):
    """Only the part of a film from the first rod on."""
    first = next(
        i for i, row in enumerate(rows) if "hooks from" in row[1] or row[1].startswith("Fit")
    )
    return rows[first:]


def sway_rows(data):
    """Frame numbers into the two sway tests, slowed down, with a pause at the end."""
    n = len(data["sway_braced"])
    moving = round((data["sway_braced"][-1, 0] - data["sway_braced"][0, 0]) / SWAY_RATE * FPS)
    return [min(n - 1, round(k / moving * n)) for k in range(moving + 2 * FPS)]


def shots(events, end):
    """Split the run into jobs with a caption, camera, and speed."""
    jobs = [e for e in events if "bolted" not in e and "fitted" not in e]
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
        elif word in ("Fit", "Tighten"):
            view = text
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
        look = VIEWS[view] if view in VIEWS else brace_view(view)
        target = np.array([*look[0], *look[1:]])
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


def _arrow(scene, a, b, radius, rgba):
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9), rgba
    )
    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, radius, a, b)
    scene.ngeom += 1


def _rod(scene, state, name):
    model = state.model
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) >= 0:
        return  # a rod with a body of its own is drawn where it lies
    ends = [state.site(f"{name}_{end}").xpos for end in (0, 1)]
    _connector(scene, *ends, ROD_DRAWN * ROD_RADIUS, ROD_COLOR)


def _caption(image, text, note, fonts):
    draw = ImageDraw.Draw(image, "RGBA")
    width, height = image.size
    band = round(height * 0.115)
    draw.rectangle((0, height - band, width, height), fill=(12, 14, 18, 190))
    x, y = round(width * 0.025), height - band
    draw.text((x, y + band * 0.13), text, font=fonts[0], fill=(255, 255, 255))
    draw.text((x, y + band * 0.58), note, font=fonts[1], fill=(205, 212, 222))


def reel(data, part):
    """Every frame of the film: rows of the build, then frame numbers of the sway tests."""
    rows = film(json.loads(str(data["events"])), float(data["frames"][-1, 0]))
    if part == "bracing":
        rows = bracing(rows)
    return rows + (sway_rows(data) if "sway_braced" in data else [])


def sway_frame(model, state, renderer, camera, data, index, fonts):
    """Both sway tests side by side at the same moment."""
    big, small = fonts
    halves = []
    push = np.array([0, 0, top(10) * IN])

    def start(frames):
        first = mujoco.MjData(model)
        first.qpos[:] = frames[0, 1:]
        mujoco.mj_kinematics(model, first)
        column = first.body("column_al")
        return column.xpos + column.xmat.reshape(3, 3) @ push

    for kind in ("unbraced", "braced"):
        frames = data[f"sway_{kind}"]
        state.qpos[:] = frames[index, 1:]
        mujoco.mj_kinematics(model, state)
        mujoco.mj_camlight(model, state)
        column = state.body("column_al")
        eave = column.xpos + column.xmat.reshape(3, 3) @ push
        moved = np.linalg.norm(eave - start(frames))
        for i in range(model.ngeom):
            loose = model.body(model.body_rootid[model.geom_bodyid[i]]).name in ROBOT_RODS
            drawn = model.geom_rgba[i, 3] > 0 and "_rod_" in model.geom(i).name
            if loose or drawn:
                model.geom_group[i] = 0 if kind == "braced" else 4
        renderer.update_scene(state, camera)
        if kind == "braced":
            for rod in build_rods():
                _rod(renderer.scene, state, rod.name)
        _arrow(renderer.scene, eave + [0, 1.6, 0], eave + [0, 0.15, 0], 0.07, (0.9, 0.2, 0.1, 1))
        image = Image.fromarray(renderer.render())
        draw = ImageDraw.Draw(image, "RGBA")
        width, height = image.size
        draw.rectangle((0, 0, width, round(height * 0.13)), fill=(12, 14, 18, 190))
        draw.text((width * 0.04, height * 0.02), SWAY[kind], font=big, fill=(255, 255, 255))
        text = f"eave has moved {moved * 1000:.0f} mm"
        draw.text((width * 0.04, height * 0.075), text, font=small, fill=(205, 212, 222))
        halves.append(np.asarray(image))
    return Image.fromarray(np.hstack(halves))


def render_chunk(recording, first, last, path, size, step, part):
    with np.load(recording, allow_pickle=False) as saved:
        data = {k: saved[k] for k in saved.files}
    frames, events = data["frames"], json.loads(str(data["events"]))
    rows = reel(data, part)[first:last:step]
    robot = any(e["text"].startswith("Robot") for e in events)
    if robot:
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
        elif "_rod_" in name:
            bolts.setdefault(name.split("_", 1)[1].rsplit("_", 1)[0], []).append(i)
    for rod in ROBOT_RODS if robot else ():
        model.geom(f"{rod}_bar").size[0] *= ROD_DRAWN
        model.geom(f"{rod}_bar").rgba[:] = ROD_COLOR
        for i in bolts.pop(rod):
            model.geom_rgba[i, 3] = 0  # it has heads of its own in place of these nuts
    done = [(e["time"], e["bolted"]) for e in events if "bolted" in e]
    rods = [(e["time"], e["fitted"]) for e in events if "fitted" in e]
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
    half = None
    for row in rows:
        if isinstance(row, int):
            half = half or mujoco.Renderer(model, height, width // 2, max_geom=8000)
            for geoms in bolts.values():
                model.geom_group[geoms] = 0
            look = SWAY_VIEW
            camera.lookat[:] = look[0]
            camera.distance, camera.azimuth, camera.elevation = look[1:]
            image = sway_frame(model, state, half, camera, data, row, (big, small))
            _caption(image, SWAY_TEXT, SWAY_NOTE, (big, small))
            writer.stdin.write(np.asarray(image).tobytes())
            continue
        time, text, extra, rate, view = row
        index = min(np.searchsorted(frames[:, 0], time), len(frames) - 1)
        state.qpos[:] = frames[index, 1:]
        mujoco.mj_kinematics(model, state)
        mujoco.mj_camlight(model, state)
        fitted = [name for t, name in done if t <= time]
        braces = [name for t, name in rods if t <= time]
        for name in fitted + braces:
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
        for name in braces:
            _rod(renderer.scene, state, name)
        image = Image.fromarray(renderer.render())
        note = f"{len(fitted)} of {JOINTS} joints bolted   |   "
        note += f"{len(braces)} of {len(rods)} rods fitted, drawn thicker   |   " if braces else ""
        note += f"shown at {rate:g}x speed"
        note += f"   |   {extra}" if extra else ""
        _caption(image, text, note, (big, small))
        writer.stdin.write(np.asarray(image).tobytes())
    writer.stdin.close()
    if writer.wait():
        raise RuntimeError("ffmpeg failed")
    renderer.close()
    if half:
        half.close()
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--size", type=int, nargs=2, default=(1280, 720))
    parser.add_argument("--workers", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--part", choices=("all", "bracing"), default="all")
    parser.add_argument("--stills", type=int, help="save this many sample PNGs instead")
    args = parser.parse_args()
    data = np.load(args.recording, allow_pickle=False)
    total = len(reel(data, args.part))
    print(f"{total} frames, {total / FPS:.0f} s")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as folder:
        step = max(1, total // args.stills) if args.stills else 1
        count = args.workers
        edges = [round(total * i / count / step) * step for i in range(count)] + [total]
        jobs = [
            (args.recording, a, b, Path(folder) / f"{i:02d}.mp4", tuple(args.size), step, args.part)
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
