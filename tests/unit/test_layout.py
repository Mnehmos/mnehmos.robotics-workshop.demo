import numpy as np
import pytest

from workshop.world.layout import corners, overlaps, random_layout
from workshop.world.models import SIZES


@pytest.mark.parametrize("seed", [0, 1, 7, 42, 2026, 2**32 - 1])
def test_seed_replays_clear_complete_layout(seed):
    poses = random_layout(seed)
    assert poses == random_layout(seed)
    assert tuple(pose.size for pose in poses) == SIZES
    polygons = [corners(pose) for pose in poses]
    for i, polygon in enumerate(polygons):
        assert polygon[:, 0].min() >= 0.12
        assert polygon[:, 0].max() <= 0.53
        assert np.abs(polygon[:, 1]).max() <= 0.42
        assert not any(overlaps(polygon, other) for other in polygons[i + 1 :])


def test_randomization_changes_position_and_orientation():
    a, b = random_layout(1), random_layout(2)
    assert all(abs(x.x - y.x) + abs(x.y - y.y) > 0.001 for x, y in zip(a, b))
    assert all(abs(x.yaw - y.yaw) > 0.01 for x, y in zip(a, b))


@pytest.mark.parametrize("seed", [-1, 2**32, True, 1.5, "7"])
def test_invalid_seed_rejected(seed):
    with pytest.raises(ValueError):
        random_layout(seed)
