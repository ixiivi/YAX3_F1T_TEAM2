"""align_map finds a known transform between two copies of a real map."""
import math
import os

import numpy as np
import pytest

from ieee_aslam.align_map import Target, align, load_grid, rot, wall_points

MAPS = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'maps')


@pytest.mark.parametrize('name,x,y,yaw_deg', [('left1043', 3.2, -1.5, 37.0),
                                               ('DLAB', -2.0, 4.0, -120.0)])
def test_recovers_known_pose(name, x, y, yaw_deg):
    path = os.path.join(MAPS, name + '.yaml')
    if not os.path.exists(path):
        pytest.skip(f'{path} missing')
    occ, res, origin = load_grid(path)
    target = Target(occ, res, origin)
    rng = np.random.default_rng(3)
    pts = wall_points(occ, res, origin)
    pts = pts[rng.random(len(pts)) < 0.7]          # drop 30% of the walls
    yaw = math.radians(yaw_deg)
    # the same walls, seen from a frame placed at (x, y, yaw) in the map: p_src = R^T (p - t)
    src = (pts - [x, y]) @ rot(yaw)
    src = src + rng.normal(0, 0.02, src.shape)
    best = align(src, target)[0]
    assert math.hypot(best['x'] - x, best['y'] - y) < 0.05
    assert abs((best['yaw'] - yaw + math.pi) % (2 * math.pi) - math.pi) < math.radians(0.5)
    assert best['inliers'] > 0.9
