import math
from types import SimpleNamespace

import numpy as np

from lidar_perception.fused_map import FusedMap


def test_ray_and_hit_priority():
    m = SimpleNamespace(size=60, bottom=40, center=30, scale=50, resolution=.02)
    m.mark_cell = lambda *args: FusedMap.mark_cell(m, *args)
    data = np.full((60, 60), -1, np.int8)
    m.mark_cell(data, .1, 0., 100)
    FusedMap.mark_ray(m, data, .3, 0., 0)
    m.mark_cell(data, .1, 0., 70)
    assert data[30, 24] == 100
    assert data[30, 20] == 0
    assert data[20, 20] == -1


def test_negative_infinity_is_not_clear():
    scan = SimpleNamespace(angle_min=-math.pi, angle_increment=.1, range_min=.05,
                           range_max=12., ranges=[.5, -math.inf, math.inf, math.nan])
    hits, free = FusedMap.lidar_points(SimpleNamespace(scan=scan, lidar_range=1.))
    assert len(free) == len(hits) == 1
    assert np.allclose(hits[0], (.37, 0.))
