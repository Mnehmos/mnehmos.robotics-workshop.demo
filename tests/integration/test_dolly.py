import json
from pathlib import Path

import numpy as np
import pytest

from workshop.robotics.line import Line, inspect, schedule


def test_wheel_fault_and_free_payload():
    poses = {"beam": [0, 0.085, 0.054, 1, 0, 0, 0], "tie": [0, -0.085, 0.07, 1, 0, 0, 0]}
    ok, frames = inspect(poses)
    bad, _ = inspect(poses, True)
    assert ok["passed"] and not bad["passed"]
    assert ok["travel_m"] > 0.5 and bad["travel_m"] < 0.05
    assert np.isfinite(frames).all()


@pytest.mark.parametrize("controller", ["attention", "baseline"])
def test_lot(controller):
    report = json.loads(
        (Path(__file__).resolve().parents[2] / "docs" / f"lot-{controller}.json").read_text()
    )
    rows = report.pop("builds")
    assert report == schedule(rows)
    assert len(rows) == 6 and report["ready"] == 5
    for row in rows:
        np.testing.assert_allclose(row["indexes_m"], [1.6, 3.2, 4.8], atol=0.0001)
        assert row["inspection"]["passed"] == (row["serial"] != 3)
        assert row["inspection"]["passed"] != row["countercheck"]["passed"]
    for cycle in report["cycles"]:
        ids = [a["station"] for a in cycle["active"]]
        assert len(ids) == len(set(ids))


@pytest.mark.scenario
def test_physical_transfers():
    line = Line(offset=0.0004)
    r = line.run()
    assert r["cuts"] == 2 and r["bolts"] == 2 and r["seams"] == 4
    np.testing.assert_allclose(r["indexes_m"], [1.6, 3.2, 4.8], atol=0.0001)
    assert inspect(r["poses"])[0]["passed"]
