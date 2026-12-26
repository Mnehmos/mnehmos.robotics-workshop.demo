import json

import numpy as np
import pytest

from workshop.cli import main
from workshop.robotics.adapter import MotionError, MujocoAdapter
from workshop.robotics.attention import attention_step
from workshop.runner import Run


def test_attention_favors_distal_joints_and_preserves_orientation_task():
    # Redundant translation columns plus five independent pose components.
    jac = np.column_stack((np.eye(6), np.eye(6)[:, 0]))
    update = attention_step(jac, np.ones(6))
    assert update[-1] > 4 * update[0] > 0
    np.testing.assert_allclose(jac @ update, np.ones(6), atol=0.002)


def test_controller_validation_and_legacy_replay(monkeypatch, tmp_path):
    with pytest.raises(ValueError, match="controller"):
        MujocoAdapter(controller="unknown")
    report = tmp_path / "run.json"
    captured = []

    def intercept(*args, **kwargs):
        captured.append(kwargs["controller"])
        raise StopIteration

    monkeypatch.setattr("workshop.cli.MujocoAdapter", intercept)
    for metadata, override in [
        ({}, []),
        ({"controller": "attention"}, []),
        ({"controller": "attention"}, ["--controller", "baseline"]),
    ]:
        report.write_text(json.dumps({"seed": 42, **metadata}))
        with pytest.raises(StopIteration):
            main(["--replay", str(report), "--headless", *override])
    assert captured == ["baseline", "attention", "baseline"]


def test_attention_ik_preserves_live_state_and_workspace_guards():
    adapter = MujocoAdapter(42, controller="attention")
    q = adapter.data.qpos.copy()
    adapter.solve_ik([0.40, 0.10, 0.30])
    with pytest.raises(MotionError, match="workspace"):
        adapter.solve_ik([20, 20, 20])
    np.testing.assert_array_equal(adapter.data.qpos, q)


@pytest.mark.scenario
def test_attention_cleanup_physically_verifies_and_records_controller():
    adapter = MujocoAdapter(42, controller="attention")
    run = Run(adapter)
    assert run.execute(), run.error
    report = run.report()
    assert report["controller"] == "attention"
    assert "--controller attention" in report["replay"]
    assert report["success"]
    assert len(report["grasp_evidence"]) == 6
    assert all(g["finger_contacts"] == 2 for g in report["grasp_evidence"])
    adapter.settle(1.0)
    assert run.workshop.verify_complete()
