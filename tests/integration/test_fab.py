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
