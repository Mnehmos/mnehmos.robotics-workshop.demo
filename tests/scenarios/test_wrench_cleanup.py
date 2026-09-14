import pytest

from workshop.planning import CleanupPlanner
from workshop.robotics.adapter import MujocoAdapter
from workshop.skills import Workshop


@pytest.mark.scenario
@pytest.mark.parametrize("seed", [0, 1, 7, 42])
def test_six_wrenches_physically_return_home(seed):
    adapter = MujocoAdapter(seed)
    workshop = Workshop(adapter)
    assert CleanupPlanner(workshop).run()
    assert workshop.observe().stored_count == 6
    assert workshop.verify_complete()
    assert len(workshop.receipts) == 12
    assert len(adapter.grasp_evidence) == 6
    assert all(
        item["height"] > 0.17 and item["finger_contacts"] == 2 for item in adapter.grasp_evidence
    )
    assert adapter.checked_segments == 36
    adapter.settle(1.0)
    assert workshop.verify_complete(), "Tools must remain stored after the arm releases them."
