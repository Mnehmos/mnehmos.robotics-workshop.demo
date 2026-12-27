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


def test_loaded_handoff_reserves_clearance_before_wall_contact():
    import mujoco

    adapter = MujocoAdapter(0, scene="002", controller="attention")
    arm = adapter.arm1
    arm.held_tool = "wrench_sae_nine_sixteenths"
    # Seed 0, first attention run at t=452.968 s. Vary only joint 1 to
    # reproduce a safe sweep, a near miss, and the original wall collision.
    scratch = adapter.scratch
    scratch.qpos[:] = adapter.data.qpos
    scratch.qpos[arm.qpos] = [
        -0.05642471,
        -0.89947047,
        -1.1227388,
        -1.75889454,
        -0.91865831,
        1.50328404,
        -0.58239749,
    ]
    for joint, opening in zip(arm.finger_joints, [0.00692777, 0.00703807], strict=True):
        scratch.joint(joint).qpos[0] = opening
    for yaw in (-0.05642471, -0.08):
        scratch.qpos[arm.qpos[0]] = yaw
        mujoco.mj_forward(adapter.model, scratch)
        with pytest.raises(MotionError, match="finger clearance"):
            adapter._check_handoff_wall(arm)
    scratch.qpos[arm.qpos[0]] = -0.14
    mujoco.mj_forward(adapter.model, scratch)
    adapter._check_handoff_wall(arm)


def test_uniform_retry_solves_deployed_arm_hover_and_resets_counter():
    # Seed 0 after the wall fix. The weighted seeds exhausted the iteration limit.
    adapter = MujocoAdapter(0, scene="002", controller="attention")
    adapter.deploy_arm("arm2")
    before = adapter.data.qpos.copy()
    count = adapter.ik_fallbacks
    adapter.solve_ik([1.1, 0.068, 0.24], 0.0, "arm2")
    assert adapter.ik_fallbacks == count + 1
    np.testing.assert_array_equal(adapter.data.qpos, before)
    adapter.reset(0)
    assert adapter.ik_fallbacks == 0
