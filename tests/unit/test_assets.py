import hashlib
import json

from workshop.robotics.scene import ROOT


def test_reference_robot_matches_pinned_upstream_checksums():
    root = ROOT / "sim/robots/panda"
    provenance = json.loads((root / "provenance.json").read_text())
    assert provenance["license"] == "Apache-2.0"
    for name, expected in provenance["sha256"].items():
        assert hashlib.sha256((root / name).read_bytes()).hexdigest() == expected, name
