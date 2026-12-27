import math

import numpy as np
import pytest

from workshop.robotics.adapter import MotionError, MujocoAdapter
from workshop.robotics.relay import Layout, Relay, plan


def test_relay_spacings_and_seeded_layouts():
    layout = Layout(12, 0.86)
    base, _, pads, _ = layout.geometry()
    np.testing.assert_allclose(np.linalg.norm(np.roll(base, -1, 0) - base, axis=1), 0.86)
    np.testing.assert_allclose(np.linalg.norm(pads - base, axis=1), math.hypot(0.43, 0.355))
    a = Layout(12, 0.86, 101, "oval")
    np.testing.assert_array_equal(a.geometry()[2], a.geometry()[2])
    assert not np.allclose(a.geometry()[2], Layout(12, 0.86, 202, "oval").geometry()[2])


@pytest.fixture(scope="module")
def solver():
    return MujocoAdapter(0, scene="002", controller="attention")


def test_no_fallback_and_overcrowded_failure(solver):
    layout = Layout(12, 0.34)
    station = Relay(layout)
    with pytest.raises(MotionError, match="collision"):
        station.run(plan(layout, solver))
    assert station.placed == 0
    assert station.stage == "initial"
    assert solver.ik_fallbacks == 0


@pytest.mark.scenario
def test_twelve_arm_relay_support_and_repeat(solver):
    layout = Layout(12, 0.86, 101, "jitter")
    station = Relay(layout)
    path = plan(layout, solver)
    assert not np.allclose(path[1, 0], path[1, 1])
    assert station.run(path, rounds=2, feedback_solver=solver) < 0.013
    assert station.completed == 2
    assert station.lifted == station.placed == 12
    assert solver.ik_fallbacks == 0
    start = layout.geometry()[2]
    ids = [station.m.body(f"block{i}").id for i in range(layout.n)]
    actual = station.d.xpos[ids, :2]
    assert np.all(np.linalg.norm(actual - np.roll(start, 2, axis=0), axis=1) < 0.013)
