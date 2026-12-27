import numpy as np
import pytest

from workshop.learning.policy import load_policy
from workshop.robotics.adapter import HOME, MotionError, MujocoAdapter
from workshop.runner import Run


def test_the_shipped_network_cleans_scene_001_without_the_analytic_solver():
    adapter = MujocoAdapter(7, policy=load_policy("neural"))
    run = Run(adapter)
    assert run.execute(), run.error
    controller = run.report()["controller"]
    assert controller["solves"] > 0 and controller["unreachable"] == 0
    assert "--controller neural" in run.report()["replay"]


def test_one_network_file_drives_both_mounts_in_scene_002():
    adapter = MujocoAdapter(7, scene="002", policy=load_policy("neural"))
    adapter.deploy_arm("arm2")
    for arm_id, point in (("arm1", [0.4, 0.1, 0.25]), ("arm2", [1.05, 0.1, 0.25])):
        adapter.move(point, 0.3, arm_id=arm_id)
        assert np.linalg.norm(adapter.tcp(arm_id) - point) < 0.008


def test_a_broken_network_fails_honestly_and_moves_nothing():
    policy = load_policy("neural")
    policy.params = {key: np.zeros_like(value) for key, value in policy.params.items()}
    adapter = MujocoAdapter(7, policy=policy)
    with pytest.raises(MotionError, match="policy found no joints"):
        adapter.move([0.4, 0.1, 0.25])
    assert np.allclose(adapter.data.ctrl[adapter.arm1.ctrl], HOME)
    run = Run(adapter)
    assert not run.execute()
    assert run.report()["success"] is False
