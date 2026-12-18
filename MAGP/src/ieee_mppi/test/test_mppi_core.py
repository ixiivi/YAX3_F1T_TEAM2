"""MPPI core on a real map and route (left1043): it follows the line, turns back towards it,
keeps its plan off the walls, and (on the Jetson GPU) solves fast enough for 40 Hz."""
import math
import os
import time

import numpy as np
import pytest

from ieee_mppi.mppi_core import MPPI, MPPIParams, TrackGrids, heading_of, nearest_index
from waypoint_nav.pure_pursuit import load_waypoints
from waypoint_nav.scan_match import MapMatcher

WS = os.path.expanduser('~/MAGP/MAGP')
MAP, WP = f'{WS}/maps/left1043.yaml', f'{WS}/waypoints/left1043_wp.csv'
pytestmark = pytest.mark.skipif(not (os.path.exists(MAP) and os.path.exists(WP)),
                                reason='left1043 map/route not on this machine')


@pytest.fixture(scope='module')
def track():
    xy, v = load_waypoints(WP)
    return xy, TrackGrids(MapMatcher(MAP), xy, v)


def straight_point(xy):
    """A waypoint on the straightest stretch of the route."""
    h = np.array([heading_of(xy, i) for i in range(len(xy))])
    turn = np.abs(np.angle(np.exp(1j * (np.roll(h, -10) - np.roll(h, 10)))))
    return int(np.argmin(turn))


def run(m, x, y, yaw, v, n=8):
    for _ in range(n):            # a few solves to let the plan settle (warm start)
        out = m.solve(x, y, yaw, v)
    return out


def test_grids_find_the_route(track):
    xy, g = track
    k = len(xy) // 3
    u = int((xy[k, 0] - g.ox) / g.res)
    v = g.h - 1 - int((xy[k, 1] - g.oy) / g.res)
    assert g.route_dist[v, u] < 0.05
    assert abs(int(g.route_idx[v, u]) - k) <= 1


def test_follows_the_line_on_a_straight(track):
    xy, g = track
    i = straight_point(xy)
    m = MPPI(g, MPPIParams(samples=512, max_speed=3.0), device='cpu')
    steer, v_cmd, info = run(m, xy[i, 0], xy[i, 1], heading_of(xy, i), 2.0)
    assert abs(steer) < 0.12, steer
    assert v_cmd > 1.5, v_cmd
    assert info['crash_share'] < 0.5


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_turns_back_towards_the_line(track, side):
    xy, g = track
    i = straight_point(xy)
    h = heading_of(xy, i)
    # 0.35 m to one side of the line, pointing along it
    x, y = xy[i, 0] - side * 0.35 * math.sin(h), xy[i, 1] + side * 0.35 * math.cos(h)
    m = MPPI(g, MPPIParams(samples=512, max_speed=3.0), device='cpu')
    steer, _, _ = run(m, x, y, h, 2.0)
    assert -side * steer > 0.02, (side, steer)      # left of the line -> steer right


def test_planned_path_stays_off_the_walls(track):
    xy, g = track
    m = MPPI(g, MPPIParams(samples=512, max_speed=3.0), device='cpu')
    matcher = MapMatcher(MAP)
    for k in np.linspace(0, len(xy) - 1, 6).astype(int):
        m.reset()
        run(m, xy[k, 0], xy[k, 1], heading_of(xy, k), 2.0, n=6)
        path = m.last_rollout
        assert matcher.wall_dist(path[:, 0], path[:, 1]).min() > 0.15, k
        assert nearest_index(xy, *path[-1]) != k     # it goes somewhere


def test_fast_enough_on_the_gpu(track):
    torch = pytest.importorskip('torch')
    if not torch.cuda.is_available():
        pytest.skip('no CUDA')
    xy, g = track
    i = straight_point(xy)
    m = MPPI(g, MPPIParams(samples=1024, horizon=30), device='cuda')
    run(m, xy[i, 0], xy[i, 1], heading_of(xy, i), 2.0, n=3)   # warm-up
    t0 = time.perf_counter()
    for _ in range(20):
        m.solve(xy[i, 0], xy[i, 1], heading_of(xy, i), 2.0)
    ms = (time.perf_counter() - t0) / 20 * 1000
    print(f'\nMPPI 1024 x 30 on the GPU: {ms:.1f} ms per solve')
    assert ms < 25.0                                   # 40 Hz budget


def test_a_stopped_car_with_a_braking_plan_drives_off(track):
    xy, g = track
    i = straight_point(xy)
    m = MPPI(g, MPPIParams(samples=512, max_speed=3.0), device='cpu')
    m.plan[:, 1] = -3.0                     # left over from braking hard
    _, v_cmd, _ = run(m, xy[i, 0], xy[i, 1], heading_of(xy, i), 0.0, n=4)
    assert v_cmd > 0.3, v_cmd
