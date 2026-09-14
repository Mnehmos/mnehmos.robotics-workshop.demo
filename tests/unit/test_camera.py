import math
from types import SimpleNamespace

import mujoco
import numpy as np

from workshop.camera import (
    TRANSITION_MAX_SECONDS,
    CameraDirector,
    Focus,
    Shot,
    facing_azimuth,
    parse_phase,
    shot_for,
    side_azimuth,
)

WIDE = Shot("wide", "", (0.85, 0.0, -0.23), 3.6, 225.0, -30.0)


class FakeAdapter:
    """Only what the director reads: per-arm phases, gripper sites, holders, the pad."""

    def __init__(self):
        self.manifest = SimpleNamespace(
            id="002",
            tools=(SimpleNamespace(id="wrench_m9"),),
            holder_for=lambda tool_id: SimpleNamespace(position=(0.12, -0.53, 0.35)),
            pad=SimpleNamespace(spots=(SimpleNamespace(position=(0.72, -0.12, 0.012)),)),
        )
        self.arms = {
            "arm1": SimpleNamespace(site_id=0, spec=SimpleNamespace(base=(0.0, 0.0, 0.0))),
            "arm2": SimpleNamespace(site_id=1, spec=SimpleNamespace(base=(1.44, 0.0, 0.0))),
        }
        self.data = SimpleNamespace(site_xpos=np.array([[0.3, 0.2, 0.24], [1.1, 0.1, 0.24]]))
        self.arm_phases = {}


def play(director, camera, seconds, fps=24):
    """Advance the edit; return the largest per-frame change of aim (m) and turn (degrees)."""
    largest_step, largest_turn = 0.0, 0.0
    for _ in range(round(seconds * fps)):
        aim, azimuth = np.array(camera.lookat), camera.azimuth
        director.update(camera, 1 / fps)
        largest_step = max(largest_step, float(np.linalg.norm(np.array(camera.lookat) - aim)))
        largest_turn = max(largest_turn, abs((camera.azimuth - azimuth + 180) % 360 - 180))
    return largest_step, largest_turn


def test_phase_text_splits_into_verb_and_subject():
    assert parse_phase("Hand off wrench_m9") == ("Hand off", "wrench_m9")
    assert parse_phase("Place socket_m8") == ("Place", "socket_m8")
    assert parse_phase("Deploy arm2") == ("Deploy", "arm2")


def test_the_camera_always_views_from_the_open_front_of_the_bench():
    for point in ((0.3, -0.53, 0.3), (0.72, 0.0, 0.02), (1.1, 0.0, 0.02), (-0.4, 0.0, 0.0)):
        assert math.sin(math.radians(facing_azimuth(point))) < 0  # looking toward the wall


def test_shots_follow_what_the_arms_are_doing():
    assert shot_for([], WIDE) is WIDE
    handoff = Focus("arm1", "Hand off", "wrench_sae_half", (0.72, -0.12, 0.02))
    moving = Focus("arm2", "Approach", "socket_m8", (1.2, 0.3, 0.24))
    close = shot_for([moving, handoff], WIDE)
    assert (close.kind, close.subject) == ("close", "arm1")
    apart = [
        Focus("arm1", "Lift", "a", (0.2, 0.3, 0.24)),
        Focus("arm2", "Lift", "b", (1.2, 0.0, 0.24)),
    ]
    assert shot_for(apart, WIDE).kind == "two_shot"
    assert shot_for(apart[:1], WIDE).kind == "follow"


def test_at_fast_forward_close_ups_are_kept_for_handoffs_frame_wider_and_hold_longer():
    adapter = FakeAdapter()
    camera = mujoco.MjvCamera()
    director = CameraDirector(adapter, speed=10.0)
    director.update(camera, 0.0)
    adapter.arm_phases = {"arm1": "Grasp wrench_m9"}
    play(director, camera, 4.5)
    assert director.shot.kind == "wide"  # the 2.5 s opening holds 5 s at fast-forward
    play(director, camera, 1.0)
    assert director.shot.kind == "follow"  # a grasp is a blink at 10x: no close-up
    adapter.arm_phases = {"arm1": "Hand off wrench_m9"}
    play(director, camera, 2.5)
    assert (director.shot.kind, director.shot.distance) == ("close", 1.45)


def test_shot_changes_are_smooth_moves_that_arrive_exactly_never_jumps():
    adapter = FakeAdapter()
    camera = mujoco.MjvCamera()
    director = CameraDirector(adapter)
    director.update(camera, 0.0)
    assert director.shot.kind == "wide"

    adapter.arm_phases = {"arm1": "Approach wrench_m9"}
    play(director, camera, 1.0)
    assert director.shot.kind == "wide"  # the opening shot holds 2.5 s
    step, turn = play(director, camera, 2.0 + TRANSITION_MAX_SECONDS)
    assert director.shot.kind == "follow"
    assert step < 0.05 and turn < 5.0  # the move from the wide shot never jumps

    adapter.arm_phases = {"arm1": "Approach wrench_m9", "arm2": "Hand off wrench_m9"}
    before = np.array(camera.lookat)
    step, _ = play(director, camera, 1 / 24)
    assert (director.shot.kind, director.shot.subject) == ("close", "arm2")
    assert np.linalg.norm(np.array(camera.lookat) - before) < 0.005  # starts from rest
    step, turn = play(director, camera, TRANSITION_MAX_SECONDS)
    assert step < 0.05 and turn < 5.0
    np.testing.assert_allclose(camera.lookat, (0.72, -0.12, 0.012))  # arrives exactly

    adapter.arm_phases = {}
    play(director, camera, 1.0)
    assert director.shot.kind == "close"  # brief gaps between actions do not cut away
    step, turn = play(director, camera, 2.0 + TRANSITION_MAX_SECONDS)
    assert director.shot.kind == "wide"
    assert step < 0.05 and turn < 5.0
    assert abs(camera.distance - 3.6) < 1e-6
    assert abs(camera.azimuth - 225.0) < 1e-6


def test_held_shots_stay_still_for_small_motion_and_reframe_smoothly_for_large():
    adapter = FakeAdapter()
    camera = mujoco.MjvCamera()
    director = CameraDirector(adapter)
    director.update(camera, 0.0)
    adapter.arm_phases = {"arm1": "Approach wrench_m9"}
    play(director, camera, 2.5 + TRANSITION_MAX_SECONDS + 0.5)
    assert director.shot.kind == "follow"
    still = np.array(camera.lookat)

    adapter.data.site_xpos[0] += [0.08, 0.05, 0.0]
    play(director, camera, 2.0)
    np.testing.assert_allclose(camera.lookat, still)  # inside the comfort zone: no reframing

    adapter.data.site_xpos[0] += [0.5, 0.0, 0.0]
    step, turn = play(director, camera, TRANSITION_MAX_SECONDS + 0.2)
    assert director.reframes >= 1
    assert np.linalg.norm(np.array(camera.lookat) - still) > 0.5  # it reframes on the action
    assert step < 0.05 and turn < 5.0  # smoothly


def test_close_ups_look_across_the_arm_from_the_bench_side():
    for point, base in (((0.28, -0.53, 0.2), (0.0, 0.0)), ((1.1, 0.2, 0.02), (1.44, 0.0))):
        azimuth = math.radians(side_azimuth(point, base))
        forward = np.array([math.cos(azimuth), math.sin(azimuth)])
        reach = np.array(point[:2]) - np.array(base)
        assert abs(forward @ reach) / np.linalg.norm(reach) < 1e-9  # side-on to the reach
        eye = -forward  # the camera sits on the side facing the bench centre
        assert eye @ (np.array([0.72, 0.0]) - np.array(point[:2])) > 0


def test_a_key_moment_on_the_other_arm_cuts_in_once_the_tracked_arm_moves_on():
    adapter = FakeAdapter()
    camera = mujoco.MjvCamera()
    director = CameraDirector(adapter)
    director.update(camera, 0.0)
    adapter.arm_phases = {"arm2": "Hand off wrench_m9"}
    play(director, camera, 3.0)
    assert (director.shot.kind, director.shot.subject) == ("close", "arm2")
    adapter.arm_phases = {"arm2": "Approach wrench_m9", "arm1": "Place wrench_m9"}
    play(director, camera, 1.2)
    assert (director.shot.kind, director.shot.subject) == ("close", "arm1")
