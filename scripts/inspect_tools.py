"""Tool inspection booth: one catalog tool at a time; drag rotates, scroll zooms.

    uv run python scripts/inspect_tools.py [--scene 002]

Left/Right cycle the catalog, R re-drops the tool (physics settles it), C resets the
camera, Esc closes. Presentation only: no robot, no storage, no planner.
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.inspect import Inspector  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="002", help="Scene catalog to inspect (default: 002)")
    args = parser.parse_args()
    Inspector(args.scene).show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
