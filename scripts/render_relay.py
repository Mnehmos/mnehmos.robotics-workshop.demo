"""Replay a sampled physics trace from relay.py as an MP4. Requires the video extra."""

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
from workshop.robotics.relay import Layout, build


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("movie", type=Path)
    args = parser.parse_args()
    with np.load(args.trace) as data:
        q = data["qpos"]
        info = json.loads(str(data["metadata"]))
    layout = Layout(**{k: info[k] for k in ("n", "pitch", "seed", "shape", "depth")})
    m = build(layout, True)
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
            fraction = i / len(q)
            if layout.n == 12 and info["rounds"] == 3:
                if fraction < 1 / 3:
                    cam.azimuth = 120 + 30 * fraction
                elif fraction < 2 / 3:
                    cam.azimuth = 90
                    cam.lookat[:] = [0, -1.2, 0.22]
                    cam.distance = 2.5
                    cam.elevation = -37
                else:
                    cam.azimuth = 90
                    cam.lookat[:] = [0, 0, 0.18]
                    cam.distance = 5.6
                    cam.elevation = -79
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
                f"{layout.shape.upper()}   /   SEED {layout.seed}   •   {(i + 1) * 0.04:05.2f} s",
                font=font(16, True),
                fill="white",
            )
            draw.text(
                (940, 686),
                "Frozen weights    /    No fallback",
                font=font(16),
                anchor="ra",
                fill="#9bbacd",
            )
            writer.append_data(np.asarray(img))
        draw.rectangle((0, 674, 960, 720), fill="#0a141e")
        result = "PASS" if info["success"] else "STOPPED"
        draw.text(
            (480, 696),
            f"{result}   /   {info['completed']} rounds   /   "
            f"{layout.n * info['completed']} transfers in complete rounds",
            font=font(18, True),
            fill="#67ebc1",
            anchor="mm",
        )
        for _ in range(45):
            writer.append_data(np.asarray(img))


if __name__ == "__main__":
    main()
