"""Replay a sampled physics trace from kitting.py as an MP4. Requires the video extra."""

import argparse
import json
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.display import font, visual_options
from workshop.robotics.kitting import build_shop, orders
from workshop.robotics.relay import Layout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("movie", type=Path)
    args = parser.parse_args()
    with np.load(args.trace) as data:
        q = data["qpos"]
        info = json.loads(str(data["metadata"]))
    layout = Layout(**{k: info[k] for k in ("n", "pitch", "seed", "shape", "depth")})
    m = build_shop(layout, orders(layout), True, info["fixture"])
    pads = layout.geometry()[2]
    d = mujoco.MjData(m)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0, 0, 0.15]
    cam.distance = float(max(info["span_m"]) * 1.65)
    cam.elevation = -57
    cam.azimuth = 120
    m.vis.quality.offsamples = 1
    opts = visual_options()
    with (
        mujoco.Renderer(m, height=720, width=960, max_geom=12000) as renderer,
        imageio.get_writer(
            args.movie,
            fps=25,
            codec="libx264",
            quality=8,
            macro_block_size=None,
            ffmpeg_log_level="error",
            output_params=["-movflags", "+faststart", "-threads", "2"],
        ) as writer,
    ):
        for i in range(0, len(q), 3):
            d.qpos[:] = q[i]
            mujoco.mj_forward(m, d)
            tick = i * 4
            completed = {e[2] for e in info["events"] if e[0] <= tick and e[3] == "stored"}
            kits = sum({2 * b, 2 * b + 1} <= completed for b in range(layout.n))
            active = {
                e[2]: e[1]
                for e in info["events"]
                if e[0] <= tick and e[3] == "start" and e[2] not in completed
            }
            cam.lookat[:] = [0, 0, 0.16]
            cam.azimuth = 112
            cam.distance = float(max(info["span_m"]) * 1.93)
            cam.elevation = -63
            caption = "Independent job starts"
            if (
                330 <= tick < 1350
                and [120, 1, 1, "start"] in info["events"]
                and info["fixture"]
                and any(e[1:3] == [0, 1] and "fixture" in e[3] for e in info["events"])
            ):
                cam.lookat[:] = [*pads[0], 0.14]
                cam.azimuth = 155
                cam.distance = 1.72
                cam.elevation = -39
                caption = "Arm 0 blocked    /    Arm 1 takes the level"
            elif 2380 <= tick < len(q) * 4 - 200 and active:
                starts = [
                    e for e in info["events"] if e[3] == "start" and e[0] <= tick and e[2] in active
                ]
                t, arm, job, _ = min(starts, key=lambda e: (e[1] != 4, e[0]))
                bay = job // 2
                cam.lookat[:] = [*pads[bay], 0.14]
                cam.azimuth = 215 + 360 * (bay + 0.5) / layout.n
                cam.distance = 1.8
                cam.elevation = -50
                caption = (
                    f"Arm {arm}    /    Bay {bay}    /    "
                    + info["orders"][job][0].split("_", 1)[1].replace("_", " ").upper()
                )
            elif info["retire"] is not None and any(
                e[0] <= tick and e[3] == "offline" for e in info["events"]
            ):
                caption = f"Arm {info['retire']} offline"
            renderer.update_scene(d, camera=cam, scene_option=opts)
            img = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(img)
            draw.rectangle((0, 0, 960, 50), fill="#0a141e")
            draw.text(
                (20, 12),
                f"MNEHMOS    /    {layout.n} PANDA ARMS",
                font=font(19, True),
                fill="#67ebc1",
            )
            draw.text(
                (940, 13),
                f"MUJOCO    •    {info['controller'].upper()}    /    3×",
                anchor="ra",
                font=font(16, True),
                fill="white",
            )
            draw.rectangle((0, 674, 960, 720), fill="#0a141e")
            draw.text(
                (20, 686),
                caption,
                font=font(16, True),
                fill="white",
            )
            draw.text(
                (940, 686),
                f"{tick / 100:.1f} s   /   {len(completed)} tools   /   {kits} of {layout.n} kits",
                font=font(16),
                anchor="ra",
                fill="#9bbacd",
            )
            writer.append_data(np.asarray(img))
        draw.rectangle((0, 674, 960, 720), fill="#0a141e")
        result = "PASS" if info["success"] else "STOPPED"
        draw.text(
            (480, 696),
            f"{result}   /   {info['kits']} kits   /   "
            f"{len(info['verified'])} tools verified after settling",
            font=font(18, True),
            fill="#67ebc1",
            anchor="mm",
        )
        for _ in range(45):
            writer.append_data(np.asarray(img))


if __name__ == "__main__":
    main()
