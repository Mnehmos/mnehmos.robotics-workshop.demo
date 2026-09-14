"""Exercise the actual OpenGL viewer and its controls in an invisible test window."""

import json
import sys
from pathlib import Path

import glfw
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from workshop.robotics.adapter import Cancelled, MujocoAdapter
from workshop.runner import Run
from workshop.viewer import Viewer


def two_arm_moves(adapter):
    """Both arms' next motion, handed out once (the motions from test_concurrency)."""
    tasks = {
        "arm1": adapter.move_task([0.40, 0.10, 0.30], 0.0, arm_id="arm1"),
        "arm2": adapter.move_task([1.05, -0.10, 0.30], 0.0, arm_id="arm2"),
    }
    return lambda arm_id: tasks.pop(arm_id, None)


def check_two_arms(viewer, checks):
    """Scene 002 in the same window: both arms move, pause freezes both, stop halts both."""
    adapter = MujocoAdapter(7, scene="002")
    viewer.load(adapter)
    adapter.deploy_arm("arm2")
    adapter.run_concurrent(["arm1", "arm2"], two_arm_moves(adapter))
    first, second = adapter.motion_intervals()["arm1"][-1], adapter.motion_intervals()["arm2"][-1]
    assert min(first[1], second[1]) - max(first[0], second[0]) > 0.3
    checks.append("scene 002: both arms move in the same rendered physics steps")

    viewer.run.status = "running"
    viewer.key(viewer.window, glfw.KEY_SPACE, 0, glfw.PRESS, 0)
    assert viewer.paused
    before = adapter.data.qpos.copy()
    for _ in range(3):
        viewer.draw(True)
    np.testing.assert_array_equal(before, adapter.data.qpos)
    viewer.key(viewer.window, glfw.KEY_SPACE, 0, glfw.PRESS, 0)
    assert not viewer.paused
    checks.append("scene 002: pause freezes both arms")

    next_moves = {
        "arm1": adapter.move_task([0.35, -0.10, 0.32], 0.0, arm_id="arm1"),
        "arm2": adapter.move_task([1.10, 0.10, 0.32], 0.0, arm_id="arm2"),
    }
    viewer.key(viewer.window, glfw.KEY_X, 0, glfw.PRESS, 0)
    assert adapter.cancel_requested
    try:
        adapter.run_concurrent(["arm1", "arm2"], lambda arm_id: next_moves.pop(arm_id, None))
    except Cancelled:
        pass
    else:
        raise AssertionError("Stop did not cancel the two-arm run.")
    for arm in adapter.arms.values():
        np.testing.assert_array_equal(adapter.data.ctrl[arm.ctrl], adapter.data.qpos[arm.qpos])
    viewer.run.status = "cancelled"
    checks.append("scene 002: stop halts both arms where they are")


def main():
    adapter = MujocoAdapter(7)
    viewer = Viewer(adapter, Path("artifacts/viewer-smoke-run.json"), speed=4, visible=False)
    checks = []
    try:
        viewer.draw(True)
        viewer.key(viewer.window, glfw.KEY_SPACE, 0, glfw.PRESS, 0)
        assert viewer.start_requested
        checks.append("start")
        viewer.run.status = "running"
        viewer.key(viewer.window, glfw.KEY_SPACE, 0, glfw.PRESS, 0)
        assert viewer.paused
        before = adapter.data.qpos.copy()
        for _ in range(3):
            viewer.draw(True)
        np.testing.assert_array_equal(before, adapter.data.qpos)
        viewer.key(viewer.window, glfw.KEY_SPACE, 0, glfw.PRESS, 0)
        assert not viewer.paused
        checks.append("pause does not advance physics; resume")
        viewer.key(viewer.window, glfw.KEY_C, 0, glfw.PRESS, 0)
        assert viewer.camera_preset == 1
        viewer.scroll(viewer.window, 0, 1)
        assert viewer.camera.distance < 1.40
        viewer.camera_preset = 0
        from workshop.display import make_camera

        viewer.camera = make_camera()
        checks.append("camera and zoom")
        for _ in range(3):
            viewer.key(viewer.window, glfw.KEY_C, 0, glfw.PRESS, 0)
        assert viewer.camera_preset == 3 and viewer.director is not None
        before_camera = (tuple(viewer.camera.lookat), viewer.camera.distance)
        adapter.arm_phases["arm1"] = "Approach wrench_m10"
        for _ in range(90):
            viewer.last_frame -= 0.1  # forced draws are ms apart; give each 0.1 s of edit time
            viewer.draw(True)
        adapter.arm_phases.pop("arm1", None)
        assert (tuple(viewer.camera.lookat), viewer.camera.distance) != before_camera
        viewer.dragging = True
        viewer.mouse_move(viewer.window, viewer.last_mouse[0] + 12, viewer.last_mouse[1])
        viewer.dragging = False
        assert viewer.director is None
        viewer.camera_preset = 0
        viewer.camera = make_camera()
        checks.append("follow-the-action camera moves; dragging takes the camera back")
        viewer.key(viewer.window, glfw.KEY_N, 0, glfw.PRESS, 0)
        assert viewer.reset_seed == 8 and adapter.cancel_requested
        checks.append("new seed cancels active execution")
        adapter.reset(viewer.reset_seed)
        assert adapter.seed == 8 and not adapter.cancel_requested
        viewer.run = Run(adapter)
        checks.append("reset clears cancellation")
        viewer.run.status = "running"
        viewer.key(viewer.window, glfw.KEY_X, 0, glfw.PRESS, 0)
        assert not viewer.run.execute()
        assert viewer.run.status == "cancelled"
        checks.append("stop produces cancelled outcome")
        adapter.reset(7)
        viewer.run = Run(adapter)
        viewer.snapshot_requested = True
        viewer.draw(True)
        viewer.reanchor()
        assert viewer.run.execute()
        assert viewer.run.workshop.verify_complete()
        viewer.run.save(viewer.report_path)
        viewer.snapshot_requested = True
        viewer.draw(True)
        checks.append("complete physical cleanup through rendered viewer")
        check_two_arms(viewer, checks)
        output = {
            "passed": True,
            "checks": checks,
            "input_method": "Viewer input callbacks; real GLFW/OpenGL window and renderer",
        }
        Path("artifacts/viewer-verification.json").write_text(json.dumps(output, indent=2) + "\n")
        print(json.dumps(output, indent=2), flush=True)
    finally:
        viewer.close()


if __name__ == "__main__":
    main()
