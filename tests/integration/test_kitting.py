import numpy as np
import pytest

from workshop.robotics.adapter import MotionError, MujocoAdapter
from workshop.robotics.kitting import Shop
from workshop.robotics.relay import Layout


@pytest.fixture(scope="module")
def solver():
    return MujocoAdapter(0, scene="002", controller="attention")


def test_fixture_blocks_without_moving_live_tools(solver):
    station = Shop(Layout(12, 0.78, 7), solver, True)
    before = station.d.qpos.copy()
    station.permit(0, 1, True)
    with pytest.raises(MotionError, match="fixture"):
        station.preflight(0, 1, station.path(0, 1))
    np.testing.assert_array_equal(before, station.d.qpos)
    assert not any(station.verify(j) for j in range(24))
    assert solver.ik_fallbacks == 0


@pytest.mark.scenario
def test_shared_bay(solver):
    station = Shop(Layout(12, 0.78, 7), solver, True)
    done = station.run(fail_after=3)
    assert done == list(range(24))
    assert station.grips == station.lifts == 24
    assert station.peak >= 2
    assert station.counts[3] == 1
    assert solver.ik_fallbacks == 0
    owners = {}
    for t, i, j, state in station.events:
        bay = station.jobs[j].bay
        if state == "start":
            assert bay in (i, (i - 1) % 12)
            assert t >= station.jobs[j].release
            assert bay not in owners
            owners[bay] = i
        elif state == "stored":
            assert owners.pop(bay) == i
    assert not owners


def test_trained_duration_model_reproducible():
    import json
    from pathlib import Path

    from workshop.robotics.dispatch import features, fit, predict
    from workshop.robotics.kitting import orders

    docs = Path(__file__).resolve().parents[2] / "docs"
    rows = [json.loads(line) for line in (docs / "kitting-results.jsonl").read_text().splitlines()]
    weights = np.array(json.loads((docs / "dispatch.json").read_text()))
    x, y = [], []
    for row in rows:
        if row["seed"] not in (7, 83) or row["offline"] or row["controller"] != "attention":
            continue
        layout = Layout(row["n"], row["pitch"], row["seed"], row["shape"])
        base, yaw, _, _ = layout.geometry()
        jobs = orders(layout)
        starts = {}
        for t, i, j, event in row["events"]:
            if event == "start":
                starts[i, j] = t
            if event == "stored":
                x.append(features(base, yaw, i, jobs[j]))
                y.append((t - starts[i, j]) / 100)
    assert len(x) == 48
    np.testing.assert_allclose(fit(x, y), weights, atol=1e-9)
    assert np.mean(abs(predict(np.array(x), weights) - y)) < 0.5
