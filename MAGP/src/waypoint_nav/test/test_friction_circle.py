"""The route plan's friction circle: with a floor grip, no point asks the tyres for more than
that sideways and along together, and corners are braked for before them."""
import math

import numpy as np
import pytest

from waypoint_nav import path_tools as pt

GRIP = 5.0


def stadium(straight=6.0, r=1.2, step=0.1):
    """A closed track: two straights joined by half circles of radius r."""
    pts = []
    for x in np.arange(0.0, straight, step):
        pts.append((x, -r))
    for a in np.arange(-math.pi / 2, math.pi / 2, step / r):
        pts.append((straight + r * math.cos(a), r * math.sin(a)))
    for x in np.arange(straight, 0.0, -step):
        pts.append((x, r))
    for a in np.arange(math.pi / 2, 3 * math.pi / 2, step / r):
        pts.append((r * math.cos(a), r * math.sin(a)))
    return np.array(pts)


def accels(xy, v):
    k = pt.curvature(xy, True)
    ds = np.linalg.norm(np.diff(xy, axis=0, append=xy[:1]), axis=1)
    lat = v ** 2 * k
    lon = (np.roll(v, -1) ** 2 - v ** 2) / (2 * ds)
    return k, lat, lon


@pytest.mark.parametrize('a_lat, a_lon, a_brake', [(8.0, 6.0, 4.0), (4.0, 3.0, 1.5), (5.0, 5.0, 5.0)])
def test_never_more_than_the_grip_in_all_directions_together(a_lat, a_lon, a_brake):
    xy = stadium()
    v = pt.speed_profile(xy, True, 6.0, 0.5, a_lat, a_lon, a_brake, grip=GRIP)
    k, lat, lon = accels(xy, v)
    # the lateral use at either end of a step, with the step's along-track rate
    worst = np.maximum(lat, np.roll(lat, -1))
    assert np.hypot(worst, lon).max() <= GRIP * 1.02
    assert lat.max() <= min(a_lat, GRIP) * 1.001


def test_off_is_the_old_plan():
    xy = stadium()
    old = pt.speed_profile(xy, True, 6.0, 0.5, 8.0, 6.0, 4.0, grip=0.0)
    k = pt.curvature(xy, True)
    assert old.max() == pytest.approx(6.0, rel=0.01)
    _, lat, lon = accels(xy, old)
    assert lat.max() == pytest.approx(8.0, rel=0.01)       # the corner asked for a_lat
    assert np.hypot(lat, lon).max() > 8.0                  # and for braking on top in it


def test_braking_for_a_corner_ends_before_it():
    """With all the grip used sideways in the half circle, the car has finished slowing down at
    its start: no braking at the corner's own speed limit inside it."""
    xy = stadium()
    v = pt.speed_profile(xy, True, 6.0, 0.5, 8.0, 6.0, 4.0, grip=GRIP)
    k, lat, lon = accels(xy, v)
    in_corner = k > 0.8 / 1.2
    full = in_corner & (lat > 0.98 * GRIP)
    assert full.any()
    assert (lon[full] > -0.05).all()


def test_slower_than_without_but_not_by_much_more_than_the_grip_asks():
    xy = stadium()
    ds = np.linalg.norm(np.diff(xy, axis=0, append=xy[:1]), axis=1)
    lap = lambda v: float(np.sum(ds / ((v + np.roll(v, -1)) / 2)))
    with_circle = lap(pt.speed_profile(xy, True, 6.0, 0.5, GRIP, 4.0, 3.0, grip=GRIP))
    plain = lap(pt.speed_profile(xy, True, 6.0, 0.5, GRIP, 4.0, 3.0, grip=0.0))
    assert plain < with_circle < plain * 1.25


def test_grip_left():
    assert pt.grip_left(3.0, 0.5, 0.0) == 1.0                 # off
    assert pt.grip_left(0.0, 1.0, 5.0) == 1.0                 # standing
    assert pt.grip_left(math.sqrt(5.0), 1.0, 5.0) == 0.0      # all of it sideways
    assert pt.grip_left(math.sqrt(3.0), 1.0, 5.0) == pytest.approx(0.8)   # 3-4-5
