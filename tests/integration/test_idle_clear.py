import numpy as np

from workshop.robotics.adapter import HOME, MujocoAdapter


def test_an_idle_arm_parked_over_the_pad_goes_home_instead_of_blocking():
    """Seed 7: arm 2 idled with its gripper on the pad; arm 1 deadlocked against it six times."""
    adapter = MujocoAdapter(7, scene="002")
    adapter.move([0.70, 0.0, 0.12], 0.0, arm_id="arm1")  # low, inside the shared pad area
    arm = adapter.arms["arm1"]
    assert float(np.max(np.abs(adapter.data.qpos[arm.qpos] - HOME))) > 0.05

    adapter.run_concurrent(["arm1", "arm2"], lambda arm_id: None)  # nobody has any work

    assert float(np.max(np.abs(adapter.data.qpos[arm.qpos] - HOME))) < 0.05
    assert not adapter._in_shared_zone(adapter.tcp("arm1"))
    # A second idle pass from home does nothing and ends at once.
    before = adapter.data.time
    adapter.run_concurrent(["arm1", "arm2"], lambda arm_id: None)
    assert adapter.data.time - before < 0.5
