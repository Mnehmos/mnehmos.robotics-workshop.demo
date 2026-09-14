"""Export a seeded starting layout without starting the robot."""

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.world.layout import random_layout

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--seed", type=int, default=7)
args = parser.parse_args()
print(
    json.dumps(
        {"seed": args.seed, "poses": [asdict(pose) for pose in random_layout(args.seed)]}, indent=2
    )
)
