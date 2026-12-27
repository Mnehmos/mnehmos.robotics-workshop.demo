"""Exercise the loose bolt/nut bench and optionally record the measured states."""

import argparse
import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from workshop.robotics.loose import Cell


def draw_rails(sc, d, n):
    # Display-only housings follow the independent Cartesian slide coordinates.
    def block(where, dims, color):
        g = sc.geoms[sc.ngeom]
        mj.mjv_initGeom(
            g,
            mj.mjtGeom.mjGEOM_BOX,
            np.array(dims, dtype=float) * 0.5,
            np.array(where, dtype=float),
            np.eye(3).ravel(),
            np.array([*color, 1], np.float32),
        )
        sc.ngeom += 1

    metal = (0.39, 0.48, 0.57)
    navy = (0.075, 0.14, 0.21)
    end = 0.06 * n + 0.105
    for s in (-1, 1):
        block((s * end, -0.14, -0.038), (0.036, 0.047, 0.90), metal)
        block((s * end, -0.14, -0.47), (0.105, 0.49, 0.04), navy)
        block((s * (0.06 * n + 0.005), d.qpos[0] - 0.33, -0.075), (0.01, 0.21, 0.16), navy)
        block((s * (0.06 * n + 0.025), -0.27, -0.16), (0.04, 0.37, 0.022), metal)
    for name, sign, color, z in [
        ("top", 1, (0.85, 0.28, 0.08), 0.334),
        ("low", -1, (0.05, 0.60, 0.62), -0.406),
    ]:
        x, y, h = d.body(name).xpos
        block((0, -0.14, z), (end * 2, 0.066, 0.055), navy)
        block((0, -0.175, z), (end * 2, 0.006, 0.026), metal)
        block((x, -0.14, z), (0.10, 0.08, 0.075), color)
        block((x, -0.16, z - sign * 0.043), (0.047, 0.51, 0.036), metal)
        block((x, y, z - sign * 0.043), (0.076, 0.073, 0.059), color)
        anchor = z - sign * 0.043
        block((x, y, (anchor + h) / 2 + sign * 0.06), (0.024, 0.024, abs(anchor - h) - 0.12), navy)


def movie(cell, path):
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw

    from workshop.display import font

    n = cell.n
    frames = cell.frames
    cam = mj.MjvCamera()
    d = mj.MjData(cell.m)
    cell.m.vis.quality.offsamples = 0
    # Only this isolated replay data receives recorded poses.
    with (
        mj.Renderer(cell.m, height=450, width=800) as renderer,
        imageio.get_writer(
            path,
            fps=15,
            codec="libx264",
            macro_block_size=None,
            output_params=["-crf", "22", "-movflags", "+faststart", "-threads", "2"],
        ) as writer,
    ):
        k = 0
        while k < len(frames):
            t, i, label, q = frames[k]
            d.qpos[:] = q
            mj.mj_forward(cell.m, d)
            x = 0.12 * (i - (n - 1) / 2)
            if t < 1.8:
                shot = (0, -0.224, -0.025, 1.18, 112, -22)
            elif label == "Inspect all joints":
                shot = (0, 0, -0.045, max(0.83, n * 0.17), 94, -21)
            elif label in ("Find pair", "Reach loose hardware", "Pinch", "Extract"):
                shot = (x, -0.235, -0.055, 0.62, 105, -31 if i % 2 == 0 else 10)
            elif label == "Present":
                shot = (x, -0.132, -0.035, 0.82, 102, -26)
            elif label in ("Insert through both plates", "Start nut"):
                shot = (x, 0, -0.018, 0.205, 94, -4)
            elif label == "Turn bolt":
                shot = (x, 0, -0.01, 0.215, 81, 18 if i % 2 else -16)
            else:
                shot = (x, -0.055, -0.021, 0.78, 110, -26)
            cam.lookat[:] = shot[:3]
            cam.distance, cam.azimuth, cam.elevation = shot[3:]
            renderer.update_scene(d, cam)
            draw_rails(renderer.scene, d, n)
            pic = Image.new("RGB", (800, 520), "#10202c")
            pic.paste(Image.fromarray(renderer.render()), (0, 30))
            draw = ImageDraw.Draw(pic)
            draw.text(
                (14, 6), "JOINT TEST    /    LOOSE HARDWARE", font=font(14, True), fill="#ffc764"
            )
            draw.text(
                (786, 6),
                f"MuJoCo    /    {t:.2f} s",
                anchor="ra",
                font=font(14, True),
                fill="white",
            )
            draw.text((14, 489), label, font=font(17, True), fill="white")
            draw.text(
                (786, 489),
                f"PAIR    {i + 1:02} / {n:02}",
                anchor="ra",
                font=font(16, True),
                fill="#79d7d1",
            )
            writer.append_data(np.asarray(pic))
            k += 3 if i == 0 or label == "Inspect all joints" else (7 if n <= 4 else 16)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pairs", type=int, choices=range(1, 17), default=4)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--record", type=Path)
    parser.add_argument("--report", type=Path, default=Path("artifacts/loose.json"))
    args = parser.parse_args()
    cell = Cell(args.pairs, args.seed)
    result = {"seed": args.seed, "requested": args.pairs}
    try:
        result.update(cell.run())
        result["success"] = True
    except RuntimeError as exc:
        result.update(success=False, reason=str(exc), time=cell.d.time)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(result, indent=2) + "\n")
    print(result)
    if args.record:
        args.record.parent.mkdir(parents=True, exist_ok=True)
        movie(cell, args.record)
    return 0 if result["success"] else 1


if __name__ == "__main__":
    sys.exit(main())
