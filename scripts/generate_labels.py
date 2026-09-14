"""Create simple printed size labels from text; these are presentation-only assets.

Scene 001 keeps its historical `label_<size>.png` names; scene 002 labels are keyed by
tool id (`label_<tool_id>.png`). Output is deterministic for a fixed catalog.
"""

import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.scenes import SCENES  # noqa: E402

root = Path(__file__).resolve().parents[1] / "sim" / "assets"
root.mkdir(parents=True, exist_ok=True)
try:
    font = ImageFont.truetype("C:/Windows/Fonts/seguisb.ttf", 83)
except OSError:
    font = ImageFont.load_default(size=83)


def write_label(name: str, text: str) -> None:
    image = Image.new("RGB", (256, 128), "#15222b")
    draw = ImageDraw.Draw(image)
    fill = "#dce8ec" if len(text) <= 3 else "#e8f2f5"
    draw.text((128, 57), text, anchor="mm", font=font, fill=fill)
    image.save(root / f"label_{name}.png")


for scene in SCENES:
    for tool in scene.tools:
        if scene.id == "001":
            write_label(tool.size_label, tool.size_label)  # historical names
        else:
            write_label(tool.id, tool.size_label)

print(root)
