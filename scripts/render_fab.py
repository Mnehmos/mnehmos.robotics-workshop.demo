"""Replay the skid fabrication run with tool close-ups and illustrative arc effects."""

import argparse
import json
import math
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.display import font, visual_options
from workshop.robotics.fab import X, build

W, H = 960, 640


def arc(img, scene, pos, cut, seed):
    cam = scene.camera[0]
    delta = pos - (scene.camera[0].pos + scene.camera[1].pos) * 0.5
    scale = H * cam.frustum_near / (cam.frustum_top - cam.frustum_bottom) / (delta @ cam.forward)
    x, y = (
        int(W / 2 + scale * (delta @ np.cross(cam.forward, cam.up))),
        int(H / 2 - scale * (delta @ cam.up)),
    )
    rng = np.random.default_rng(seed)
    glow = Image.new("RGBA", img.size)
    draw = ImageDraw.Draw(glow)
    color = (255, 128, 29) if cut else (56, 164, 255)
    draw.ellipse((x - 33, y - 33, x + 33, y + 33), fill=(*color, 190))
    glow = glow.filter(ImageFilter.GaussianBlur(21))
    img.paste(glow, mask=glow)
    draw = ImageDraw.Draw(img)
    for _ in range(32 if cut else 18):
        a = rng.uniform(0, math.tau)
        length = rng.uniform(10, 112)
        dx, dy = math.cos(a) * length, math.sin(a) * length * 0.62
        draw.line(
            (x + 0.74 * dx, y + 0.74 * dy, x + dx, y + dy),
            fill=rng.choice(["#ffd47f", "#fff4cb", "#ff9347"]),
            width=1,
        )
    r = int(rng.integers(5, 10))
    draw.ellipse((x - r, y - r, x + r, y + r), fill="white")


def camera(cam, name, idx, t):
    x = X[idx]

    def view(x, y, z, r, az, el):
        cam.lookat[:] = [x, y, z]
        cam.distance = r
        cam.azimuth = az
        cam.elevation = el

    if t < 2.1:
        view(0, 0, 0.19, 2.65, 116 + t * 4, -48)
    elif name.startswith("Trim"):
        view(x, 0.26, 0.118, 0.48, 65 if idx else 115, -34)
    elif name.startswith("Fit"):
        y = 0.139 if "rear" in name else -0.139
        view(0, y, 0.11, 0.90, 46 if y > 0 else 318, -48)
    elif name.startswith("Weld"):
        near = "near" in name
        view(x, 0.06 if near else 0.11, 0.065, 0.35, 58 if near else 240, -29)
    elif name.startswith("Drive"):
        view(x, -0.085, 0.105, 0.31, 62 if idx else 117, -24)
    else:
        view(0, 0, 0.06, 0.64, 116 + (t - 76) * 7, -56)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("trace", type=Path)
    p.add_argument("video", type=Path)
    p.add_argument("--preview", action="store_true")
    args = p.parse_args()
    with np.load(args.trace) as tr:
        q = tr["qpos"]
        labels = json.loads(str(tr["labels"]))
        report = json.loads(str(tr["report"]))
    tooled = report.get("tooled", False)
    m = build(True, tooled)
    m.vis.quality.offsamples = 1
    m.vis.quality.shadowsize = 1024
    d = mj.MjData(m)
    cam = mj.MjvCamera()
    opts = visual_options()
    frames = range(0, len(q), 3)
    if args.preview:
        frames = [int(t * 25) for t in (1, 3.6, 10.8, 19, 28.5, 39.6, 56, 66, 72.6, 77.3)]
        if tooled:
            frames = [int(t * 25) for t in (1, 4, 12, 21, 30, 43.7, 48, 69, 80, 83, 93, 100)]
    with (
        mj.Renderer(m, height=H, width=W, max_geom=2000) as renderer,
        imageio.get_writer(
            args.video,
            fps=25,
            codec="libx264",
            quality=7,
            output_params=["-movflags", "+faststart", "-threads", "2"],
        ) as writer,
    ):
        for k in frames:
            d.qpos[:] = q[k]
            mj.mj_forward(m, d)
            name, progress, cuts, seams, bolts = labels[k]
            idx = int("2 of 2" in name)
            t = k * 0.04
            camera(cam, name, idx, t)
            if tooled:
                if t < 2.1:
                    cam.distance = 2.95
                elif name.startswith("Trim"):
                    cam.lookat[2] = 0.116
                    cam.distance = 0.46
                elif name.startswith("Index"):
                    cam.lookat[:] = [0.11, 0.05, 0.28]
                    cam.distance = 0.47
                    cam.elevation = -17
                    cam.azimuth = 20
                elif name.startswith("Weld"):
                    cam.distance = 0.37
                    cam.lookat[2] = 0.092
                    cam.azimuth = 43 if "near" in name else 225
                elif name.startswith("Drive"):
                    cam.distance = 0.265
                    cam.lookat[2] = 0.121
                    cam.elevation = -19
                elif t > 98:
                    cam.azimuth = 105 + 9 * (t - 98)
                    cam.distance = 0.68
            renderer.update_scene(d, camera=cam, scene_option=opts)
            scene = renderer.scene
            if tooled:
                for i in (0, 1, 3):
                    hand = d.body(f"p{i}_hand")
                    start = hand.xpos + hand.xmat.reshape(3, 3) @ np.array([0.024, 0, 0.052])
                    end = d.body(f"p{i}_link5").xpos
                    ctrl = hand.xpos + hand.xmat.reshape(3, 3) @ np.array([0.235, 0, -0.10])
                    prev = start
                    for t0 in np.linspace(0, 1, 18)[1:]:
                        cur = start * (1 - t0) ** 2 + 2 * t0 * (1 - t0) * ctrl + end * t0**2
                        g = scene.geoms[scene.ngeom]
                        mj.mjv_initGeom(
                            g,
                            mj.mjtGeom.mjGEOM_CAPSULE,
                            np.ones(3),
                            np.zeros(3),
                            np.eye(3).ravel(),
                            np.array([0.046, 0.061, 0.075, 1.0], np.float32),
                        )
                        mj.mjv_connector(g, mj.mjtGeom.mjGEOM_CAPSULE, 0.006, prev, cur)
                        scene.ngeom += 1
                        prev = cur
            for j in range(4):
                count = (
                    17
                    if j < seams
                    else int(progress * 17)
                    if j == seams and name.startswith("Weld")
                    else 0
                )
                for n in range(count):
                    g = scene.geoms[scene.ngeom]
                    mj.mjv_initGeom(
                        g,
                        mj.mjtGeom.mjGEOM_ELLIPSOID,
                        np.array([0.0026, 0.003, 0.003]),
                        np.array([X[j % 2] - 0.021 + n * 0.0026, 0.064 if j < 2 else 0.106, 0.051]),
                        np.eye(3).ravel(),
                        np.array([0.62, 0.68, 0.76, 1], np.float32),
                    )
                    scene.ngeom += 1
            img = Image.fromarray(renderer.render())
            if "LIVE" in name:
                arc(
                    img,
                    scene,
                    d.site("tip1" if name.startswith("Trim") else "tip3").xpos,
                    name.startswith("Trim"),
                    k,
                )
            draw = ImageDraw.Draw(img)
            ink = "#0b151d"
            mint = "#63e6ca"
            draw.rectangle((0, 0, W, 51), fill=ink)
            draw.text(
                (21, 13),
                "MNEHMOS   /   FAB 02" if tooled else "MNEHMOS   /   FAB 01",
                font=font(20, True),
                fill=mint,
            )
            draw.text(
                (W - 20, 15),
                f"STEEL SKID     •     {report['controller'].upper()}     /     3× SIM",
                font=font(16, True),
                anchor="ra",
                fill="white",
            )
            draw.rectangle((0, H - 67, W, H), fill=ink)
            title = name.split("  /")[0]
            if tooled:
                title = (
                    title.replace("Trim stock", "Plasma cut")
                    .replace("Weld ", "MIG  /  ")
                    .replace("Drive captive bolt", "M12 socket")
                )
                if name.startswith("Trim") and "LIVE" in name:
                    gap = (d.site("tip1").xpos[2] - d.body("beam").xpos[2] - 0.004) * 1000
                    title += f"    {gap:.1f} mm gap"
                if name.startswith("Index"):
                    title += f"    {math.degrees(d.joint('index').qpos[0]):.0f}°"
            if name.startswith("Drive") and 0 < progress < 1:
                turns = d.joint(f"spin{idx}").qpos[0] / math.tau
                title += f"    {turns:.1f} rev"
            draw.text((21, H - 46), title, font=font(20, True), fill="white")
            draw.text(
                (W - 20, H - 44),
                f"CUT  {cuts}/2      WELD  {seams}/4      BOLT  {bolts}/2",
                anchor="ra",
                font=font(17, True),
                fill=mint,
            )
            draw.rectangle((0, H - 4, int(W * (k + 1) / len(q)), H), fill="#ffa948")
            writer.append_data(np.asarray(img))
        for _ in range(36):
            writer.append_data(np.asarray(img))


if __name__ == "__main__":
    main()
