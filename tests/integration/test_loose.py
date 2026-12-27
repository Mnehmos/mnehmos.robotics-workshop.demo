import mujoco
import pytest

from workshop.robotics.loose import Cell


def test_drawer_to_joint():
    cell = Cell(1)
    assert cell.m.neq == 0
    for part in ("bolt0", "nut0"):
        body = cell.m.body(part)
        assert cell.m.body_gravcomp[body.id] == 0
        assert cell.m.jnt_type[body.jntadr[0]] == mujoco.mjtJoint.mjJNT_FREE
    result = cell.run()
    assert 58 < result["stroke_mm"] < 62
    assert result["pairs"][0]["advance_mm"] == pytest.approx(32, abs=0.2)
    assert not cell.touch("bolt0", "drawer")
    assert not cell.touch("nut0", "drawer")


def test_offset_misses_the_nut():
    with pytest.raises(RuntimeError, match="misalignment"):
        Cell(1, 6).run(offset=0.004)


def test_nut_cannot_be_pushed_on_without_rotation():
    with pytest.raises(RuntimeError, match="insufficient rotation"):
        Cell(1, 5).run(turns=0)
