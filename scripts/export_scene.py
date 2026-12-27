"""Regenerate the portable MJCF scenes from the source composer."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.robotics.dual_body import build_dual_body  # noqa: E402
from workshop.robotics.scene import ROOT, build_scene  # noqa: E402
from workshop.scenes import SCENES  # noqa: E402

NAMES = {"001": "wrench_bench.xml", "002": "expanded_workshop.xml"}

for scene in SCENES:
    path = ROOT / "sim" / "scenes" / NAMES[scene.id]
    build_scene(path, manifest=scene)
    print(path)

for job, name in (("bench", "dual_body.xml"), ("roof", "dual_body_roof.xml")):
    path = ROOT / "sim" / "scenes" / name
    build_dual_body(path, job)
    print(path)
