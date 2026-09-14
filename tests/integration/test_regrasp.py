from workshop.robotics.adapter import MujocoAdapter


def test_a_wrench_behind_arm_1s_base_is_held_the_right_way_round_and_hangs():
    """Seed 1: wrench_m14 lies behind arm 1's base, where the default grip only reaches reversed.

    Reversed, its peg approach has no IK solution (the run stopped at 21/37). With grip candidates
    an unflipped alternative grip usually reaches it directly; otherwise the arm sets it down
    turned round and picks it up again. Either way it must end up held unreversed and hang.
    """
    adapter = MujocoAdapter(1, scene="002")
    adapter.pick("wrench_m14", "arm1")
    arm = adapter.arms["arm1"]
    assert arm.held_tool == "wrench_m14"
    assert not adapter._grip_reversed(arm, "wrench_m14")
    assert len(adapter.grasp_evidence) in (1, 2)  # a direct alternative grip, or a regrasp
    adapter.place("wrench_m14", "wall_m14")
    assert adapter.verify_tool_location("wrench_m14")
