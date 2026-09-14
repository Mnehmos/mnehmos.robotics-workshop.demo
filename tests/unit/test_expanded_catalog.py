import itertools
import math

import mujoco
import numpy as np

from workshop.robotics.scene import WALL_FACE, build_scene
from workshop.scenes import SCENE_002
from workshop.world.models import StorageKind


def test_every_holder_has_its_own_position():
    positions = [np.array(holder.position) for holder in SCENE_002.holders]
    for first, second in itertools.combinations(positions, 2):
        assert np.linalg.norm(first - second) > 0.02


def test_slot_racks_hold_every_flat_tool_in_its_own_slot():
    for rack, count in (("sae_rack", 9), ("long_tool_tray", 4)):
        slots = sorted(
            (holder for holder in SCENE_002.holders if holder.support_body == rack),
            key=lambda holder: holder.position[1],
        )
        assert len(slots) == count
        pitches = [b.position[1] - a.position[1] for a, b in zip(slots, slots[1:])]
        assert min(pitches) >= 0.066
        assert all(slot.kind is StorageKind.BENCH_SLOT for slot in slots)


def test_wall_pegs_and_rail_posts_leave_working_clearance():
    model = mujoco.MjModel.from_xml_string(build_scene(manifest=SCENE_002))
    pegs = [holder for holder in SCENE_002.holders if holder.kind is StorageKind.WALL_PEG]
    assert len(pegs) == 12
    for holder in SCENE_002.holders:
        if holder.kind is StorageKind.WALL_PEG:
            peg = model.geom(f"peg_{holder.id}")
            assert peg.pos[1] + peg.size[1] - WALL_FACE >= 0.070, holder.id
        elif holder.kind is StorageKind.RAIL_POST:
            tool = SCENE_002.tool(holder.tool_id)
            bore = tool.size_mm / 2000 + 0.001
            post_radius = model.geom(f"post_{holder.id}").size[0]
            assert math.isclose(bore - post_radius, 0.0015, abs_tol=1e-9), holder.id
