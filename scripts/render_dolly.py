"""Replay individual pallet traces aligned to the indexed line schedule."""

import argparse
import json
import math
import sys
from copy import deepcopy
from pathlib import Path
from xml.etree import ElementTree as ET

import imageio.v2 as imageio
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from render_fab import arc

from workshop.display import font, visual_options
from workshop.robotics.line import GOLD, PITCH, assemble, geom, product
from workshop.robotics.scene import _scene_skeleton
from workshop.scenes import SCENE_001


def composite():
    root = assemble(True)
    world = root.find("worldbody")
    for i in range(2):
        for key in ["beam", "pallet"]:
            part = deepcopy(world.find(f"body[@name='{key}']"))
            for el in part.iter():
                if el.get("name"):
                    el.set("name", f"dup{i}_" + el.get("name"))
            world.append(part)
    world.find("geom[@name='table']").set("rgba", ".20 .26 .31 1")
    world.findall("geom")[-1].set("rgba", ".14 .18 .23 1")
    for x in np.arange(-0.45, 5.4, 0.2):
        geom(world, [x, -0.775, -0.139], [0.053, 0.02, 0.001], GOLD, euler="0 0 .32")
    for i in range(3):
        for y in [-0.215, 0.215]:
            geom(world, [i * PITCH, y, -0.138], [0.22, 0.006, 0.002], GOLD)
    return compile_xml(root)


def compile_xml(root):
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.vis.quality.offsamples = 1
    m.vis.quality.shadowsize = 1024
    return m


def gauge(poses):
    root = _scene_skeleton(SCENE_001)
    w = root.find("worldbody")
    ET.SubElement(w, "light", pos="0 0 1.5", dir="0 0 -1")
    geom(w, [0.5, 0, -0.04], [2, 0.7, 0.04], ".185 .24 .29 1")
    for y in [-0.205, 0.205]:
        geom(w, [0.45, y, 0.0002], [1, 0.004, 0.0002], GOLD)
        for k in range(-5, 16):
            geom(w, [k * 0.1, y, 0.0004], [0.002, 0.024, 0.0004], ".8 .84 .90 1")
    geom(w, [0.5, 0, 0.0001], [0.004, 0.18, 0.0001], ".11 .78 .58 1")
    product(w, poses, True)
    return compile_xml(root)


def draw(img, label, desc, aux, tone="#55e6cb"):
    g = ImageDraw.Draw(img)
    ink = "#0a141d"
    g.rectangle((0, 0, 960, 49), fill=ink)
    g.text((20, 12), "D310    /    BIN DOLLY", font=font(20, True), fill="#55e6cb")
    g.text((940, 15), label, anchor="ra", font=font(16, True), fill="white")
    g.rectangle((0, 577, 960, 640), fill=ink)
    g.text((20, 597), desc, font=font(19, True), fill="white")
    g.text((940, 598), aux, font=font(17, True), fill=tone, anchor="ra")
    return np.asarray(img)


def view(camera, xyz, distance, az, el):
    camera.lookat[:] = xyz
    camera.distance = distance
    camera.azimuth = az
    camera.elevation = el


def load(folder, idx):
    with np.load(folder / f"attention{idx}.npz") as data:
        return (
            data["qpos"],
            json.loads(str(data["labels"])),
            json.loads(str(data["report"])),
            data["qc"],
        )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("video", type=Path)
    p.add_argument("--sample", action="store_true")
    a = p.parse_args()
    lot = [load(a.folder, k) for k in range(6)]
    m = composite()
    assert m.nq == 96
    d = mj.MjData(m)
    cam = mj.MjvCamera()
    opts = visual_options()

    # Follow serial 04 alongside earlier and later units in the steady portion.
    def state(cycle, second, index=False):
        out = []
        for station in range(3):
            q, meta, r, _ = lot[cycle - station]
            start, end = r["windows"][station * 2 : station * 2 + 2]
            first = r["windows"][station * 2 - 1] if station else 0
            frame = min(
                (start if index else first) + round(second * 25), (end if index else start) - 1
            )
            out.append((q[frame], meta[frame]))
        q0, q1, q2 = [x[0] for x in out]
        # Original model contains one dolly. Two extra plate and pallet
        # pairs share the view, each driven by its own recorded coordinates.
        d.qpos[:80] = q0
        d.qpos[28:38] = q1[28:38]
        d.qpos[:10] = q2[:10]
        d.qpos[59:79] = q2[59:79]
        d.qpos[80:96] = np.r_[q1[38:45], q1[79], q2[38:45], q2[79]]
        mj.mj_forward(m, d)
        return [x[1] for x in out]

    shots = [
        (3, 0, 8, "Line", "Five arms   /   Three fabrication stations"),
        (3, 9, 14, "Cut", "01    Plasma trim   /   8 mm plate"),
        (3, 17, 26, "Fit", "01    Fit rear bin stop"),
        (3, 0, 4.6, "Index", "Pallet transfer   /   1.6 m"),
        (4, 2, 8, "Weld", "02    Weld rear stop"),
        (4, 17, 25, "Flip", "02    Reverse the torch   /   Far seam"),
        (4, 0, 4.6, "Index", "Pallet transfer   /   1.6 m"),
        (5, 0, 9, "Boltfit", "03    Fit removable stop"),
        (5, 11, 20, "Bolt", "03    Drive left M12 bolt"),
        (5, 23, 32, "Bolt2", "03    Drive right M12 bolt"),
        (5, 0, 4.6, "Index", "Transfer to inspection"),
    ]
    with imageio.get_writer(
        a.video,
        fps=25,
        quality=7,
        codec="libx264",
        output_params=["-threads", "2", "-movflags", "+faststart"],
    ) as writer:

        def qa(n, opener=False):
            _, _, r, q = lot[n]
            qm = gauge(r["poses"])
            qd = mj.MjData(qm)
            passed = r["inspection"]["passed"]
            with mj.Renderer(qm, height=640, width=960) as renderer:
                for k in [32] if a.sample else range(len(q)):
                    qd.qpos[:] = q[k]
                    mj.mj_forward(qm, qd)
                    pos = qd.body("dolly").xpos[0]
                    view(
                        cam,
                        [pos, 0.0, 0.10],
                        0.76,
                        149 - k * 0.79 if opener else 91 + k * 0.86,
                        -33,
                    )
                    renderer.update_scene(qd, camera=cam, scene_option=opts)
                    img = Image.fromarray(renderer.render())
                    desc = (
                        "Loaded parts carrier    /    3 kg bin"
                        if opener
                        else f"04    Roll test   /   Unit {n + 1:02}"
                    )
                    label = "MUJOCO    /    REAL TIME"
                    frame = draw(img, label, desc, f"{round(1000 * pos)} mm")
                    writer.append_data(frame)
                if not opener:
                    title = (
                        "PASS   •   All four wheels rolling"
                        if passed
                        else "REJECT   •   Seized wheel"
                    )
                    frame = draw(
                        img,
                        label,
                        title,
                        f"{round(1000 * pos)} mm   /   500 mm minimum",
                        "#55e6cb" if passed else "#ff9772",
                    )
                    for _ in range(1 if a.sample else 36):
                        writer.append_data(frame)

        qa(3, True)
        with mj.Renderer(m, height=640, width=960, max_geom=5000) as renderer:
            for cycle, lo, hi, shot, title in shots:
                for tick in (
                    [int((lo + hi) * 12.5)]
                    if a.sample
                    else range(round(lo * 25), round(hi * 25), 3)
                ):
                    t = tick / 25
                    labels = state(cycle, t, shot == "Index")
                    info = "UNIT 04"
                    if shot == "Line":
                        view(cam, [1.57, 0, 0.065], 5.03, 106 + t * 1.6, -45)
                        info = "INDEXED FLOW"
                    if shot == "Cut":
                        view(cam, [0.14, 0.26, 0.111], 0.5, 62, -35)
                    if shot == "Fit":
                        view(cam, [0, 0.16, 0.098], 0.89, 53, -44)
                    if shot == "Index":
                        x = d.body(["pallet", "dup0_pallet", "dup1_pallet"][cycle - 3]).xpos[0]
                        view(
                            cam,
                            [x, 0, 0.006],
                            1.06,
                            235 if cycle == 4 else 72,
                            -50 if cycle == 4 else -31,
                        )
                    if shot == "Weld":
                        view(cam, [PITCH - 0.10, 0.065, 0.083], 0.40, 48, -26)
                    if shot == "Flip":
                        view(cam, [PITCH, 0.099, 0.115], 0.63, 240, -31)
                    if shot == "Boltfit":
                        view(cam, [PITCH * 2, -0.14, 0.09], 0.94, 317, -45)
                    if shot in ("Bolt", "Bolt2"):
                        j = int(shot == "Bolt2")
                        view(
                            cam,
                            [PITCH * 2 + [-0.1, 0.1][j], -0.085, 0.112],
                            0.32,
                            115 - j * 58,
                            -22,
                        )
                        info = f"{d.joint(f'spin{j}').qpos[0] / math.tau:.1f} turns"
                    renderer.update_scene(d, camera=cam, scene_option=opts)
                    img = Image.fromarray(renderer.render())
                    for station, tip in [(0, "tip1"), (1, "tip3")]:
                        if "LIVE" in labels[station][0] and shot in (
                            ("Cut",) if station == 0 else ("Weld", "Flip")
                        ):
                            arc(img, renderer.scene, d.site(tip).xpos, station == 0, tick)
                    writer.append_data(
                        draw(img, "SCHEDULED REPLAY    /    3×    •    EDITED", title, info)
                    )
        qa(2)
        qa(3)


if __name__ == "__main__":
    main()
