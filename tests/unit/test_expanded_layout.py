import pytest

from workshop.scenes import SCENE_002
from workshop.world.catalog import grip_shift
from workshop.world.layout import _in_zone, overlaps, sample_scatter, spawn_shapes


@pytest.mark.parametrize("seed", [0, 1, 2, 3, 4, 5, 7])
def test_full_catalog_has_a_repeatable_clear_layout_with_handoff_tools(seed):
    scene = SCENE_002
    profile = scene.scatter
    poses = sample_scatter(scene, profile, seed)
    assert len(poses) == 37
    assert tuple(pose.tool_id for pose in poses) == scene.tool_ids
    assert poses == sample_scatter(scene, profile, seed)
    assert sum(pose.handoff for pose in poses) == profile.handoff_count
    arms = [arm.id for arm in scene.arms]
    placed = []
    for pose in poses:
        tool = scene.tool(pose.tool_id)
        holder = scene.holder_for(tool.id)
        shapes = spawn_shapes(tool, pose.x, pose.y, pose.yaw, grip_shift(tool, holder))
        owner = holder.arm_id
        spawn_arm = next(arm for arm in arms if arm != owner) if pose.handoff else owner
        zones = profile.handoff_zones if pose.handoff else profile.zones
        assert any(
            zone.arm_id == spawn_arm
            and tool.kind.value in zone.kinds
            and all(
                _in_zone(shape, zone, scene.arm(spawn_arm).base, pose.x, pose.y) for shape in shapes
            )
            for zone in zones
        )
        assert not any(overlaps(shape, other) for shape in shapes for other in placed)
        placed.extend(shapes)
