import json
from pathlib import Path

import numpy as np
import pytest

from workshop.robotics.adapter import MujocoAdapter
from workshop.runner import Run

FIXTURE = Path(__file__).resolve().parents[1] / "fixtures" / "scene001_seed8_final.json"


@pytest.mark.scenario
def test_scene001_seed8_physics_matches_the_recorded_baseline_exactly():
    """Compatibility contract (spec 004 FR-016): engine refactors must not move scene 001."""
    baseline = json.loads(FIXTURE.read_text(encoding="utf-8"))
    adapter = MujocoAdapter(8)
    run = Run(adapter)
    assert run.execute(), run.error
    assert [[r.action, r.subject] for r in run.workshop.receipts] == baseline["actions"]
    assert adapter.checked_segments == baseline["checked_segments"]
    assert float(adapter.data.time) == baseline["time"]
    for key in ("qpos", "qvel", "ctrl"):
        np.testing.assert_array_equal(getattr(adapter.data, key), np.array(baseline[key]))
