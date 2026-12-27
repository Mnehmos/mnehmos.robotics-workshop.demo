import numpy as np
import pytest

from workshop.robotics.fab import Cell, MotionError


@pytest.mark.scenario
@pytest.mark.parametrize("controller", ["attention", "baseline"])
def test_skid_cell(controller):
    cell = Cell(controller)
    with pytest.raises(MotionError):
        cell.verify("beam", 1)
    with pytest.raises(MotionError):
        cell.grasp("tie")
    report = cell.run()
    assert report["fallback_count"] == 0
    assert (report["cuts"], report["seams"], report["bolts"]) == (2, 4, 2)
    assert len(report["paths"]) == 6
    for path in report["paths"]:
        assert len(path["errors_m"]) == 11
        assert max(path["errors_m"]) < 0.0025
    np.testing.assert_allclose(report["turns"], [4, 4], atol=0.02)
    np.testing.assert_allclose(report["depths_m"], [0.016, 0.016], atol=0.0005)
    for part in ["beam", "tie"]:
        connected, loose = report["peak_rise_m"][part]
        assert connected < 0.001 and loose > 0.005
    for i in range(2):
        assert cell.d.body(f"scrap{i}").xpos[2] < 0.045


@pytest.mark.scenario
@pytest.mark.parametrize("controller", ["attention", "baseline"])
def test_toolheads(controller):
    cell = Cell(controller, tooled=True)
    report = cell.run()
    assert report["fallback_count"] == 0
    assert (report["cuts"], report["seams"], report["bolts"]) == (2, 4, 2)
    assert min(report["contact_samples"]) > 20
    assert report["pass_checks"] > 4000
    assert report["max_path_deviation_m"] < 0.0015
    np.testing.assert_allclose(report["turns"], 16 / 1.75, atol=0.035)
    np.testing.assert_allclose(report["depths_m"], 0.016, atol=0.0005)
    np.testing.assert_allclose(report["spindle_turns"], report["turns"], atol=0.05)
    for connected, free in report["peak_rise_m"].values():
        assert connected < 0.001 and free > 0.005


@pytest.mark.scenario
def test_oversize_socket_cannot_turn_bolt():
    cell = Cell(tooled=True)
    # Negative control only. Move the six flats out by 4 mm before simulation.
    for k in range(6):
        cell.m.geom(f"flat{k}").pos[:2] *= 16 / 12
    with pytest.raises(MotionError, match="no socket contact"):
        cell.run()
    assert cell.d.joint("spindle").qpos[0] > 50
    assert abs(cell.d.joint("spin0").qpos[0]) < 0.05
    assert cell.bolts == 0
