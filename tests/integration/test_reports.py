import json

from workshop.robotics.adapter import MujocoAdapter
from workshop.runner import Run


def test_cancelled_run_retains_replay_state_and_preserves_previous_report(tmp_path):
    adapter = MujocoAdapter(7)
    run = Run(adapter)
    adapter.cancel_requested = True
    assert not run.execute()
    path = tmp_path / "run.json"
    run.save(path)
    report = json.loads(path.read_text())
    assert report["status"] == "cancelled"
    assert not report["success"]
    assert report["seed"] == 7
    assert report["error"]
    assert report["final_state"]["simulation_time"] == report["initial_state"]["simulation_time"]
    assert len(report["final_physics"]["qpos"]) == adapter.model.nq
    run.save(path)
    archived = list((tmp_path / "history").glob("*.json"))
    assert len(archived) == 1
    assert json.loads(archived[0].read_text()) == report
