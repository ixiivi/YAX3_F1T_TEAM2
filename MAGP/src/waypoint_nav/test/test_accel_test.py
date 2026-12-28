"""The straight-line accel / brake analysis: the lidar speed follows the real motion whatever
the wheels say, events and locked wheels are found, the IMU axis is found by itself."""
import math

import numpy as np
import pytest

from waypoint_nav import accel_test as at

# a room: an 11 x 4 m corridor with end walls and a few boxes (so the motion along it shows)
SEGS = np.array([[-2, -2, 9, -2], [9, -2, 9, 2], [9, 2, -2, 2], [-2, 2, -2, -2],
                 [3, -2, 3, -1.6], [3, -1.6, 3.4, -1.6], [7, 2, 7, 1.5], [7, 1.5, 7.5, 1.5]], float)


def raycast(x, y, rng, ang=np.linspace(-2.356, 2.356, 1081)):
    """Ranges from a laser at (x, y) looking along +x."""
    ox, oy = x + at.LASER_X, y
    dx, dy = np.cos(ang)[:, None], np.sin(ang)[:, None]
    ax, ay, bx, by = (SEGS[:, k][None, :] for k in range(4))
    ex, ey = bx - ax, by - ay
    den = dx * ey - dy * ex
    with np.errstate(divide='ignore', invalid='ignore'):
        t = ((ax - ox) * ey - (ay - oy) * ex) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
    t = np.where((t > 0) & (u >= 0) & (u <= 1), t, np.inf)
    r = t.min(1)
    return r + rng.normal(0, 0.01, r.shape), float(ang[0]), float(ang[1] - ang[0])


def drive(profile, hz=40.0, wheel=lambda t, v: v, seed=0):
    """Scans and odom of a car driving along +x: profile = [(duration, accel)] from rest."""
    rng = np.random.default_rng(seed)
    t, x, v, scans, odom = 0.0, 0.0, 0.0, [], []
    acc = []
    for dur, a in profile:
        for _ in range(int(round(dur * hz))):
            scans.append((t, *raycast(x, 0.0, rng)))
            odom.append((t, wheel(t, v)))
            acc.append((t, a))
            v = max(0.0, v + a / hz)
            x += v / hz
            t += 1.0 / hz
    return scans, np.array(odom), np.array(acc)


PROFILE = [(0.5, 0.0), (1.2, 3.0), (0.6, 0.0), (0.9, -4.0), (0.6, 0.0)]


def test_lidar_speed_follows_the_motion():
    scans, odom, _ = drive(PROFILE)
    wrong = odom.copy()
    wrong[:, 1] *= 0.8                                  # wheels read 20% low: only a first guess
    ts, dist, seen = at.lidar_track(scans, wrong)
    t, v, a = at.rates(ts, dist)
    true_v = np.interp(t, odom[:, 0], odom[:, 1])
    assert seen.mean() > 0.95
    assert np.abs(v - true_v)[(t > 0.3) & (t < t[-1] - 0.3)].max() < 0.12


def test_events_rates_and_locked_wheels():
    def locked(t, v):                                    # wheels stop at once when braking starts
        return 0.0 if 2.3 <= t < 3.3 else v
    scans, odom, _ = drive(PROFILE, wheel=locked)
    ts, dist, seen = at.lidar_track(scans, odom)
    t, v, a = at.rates(ts, dist)
    wheel_v = np.interp(t, odom[:, 0], odom[:, 1])
    events = [at.event_stats(k, i0, i1, t, v, a, wheel_v, None, None) for k, i0, i1 in at.find_events(t, v, a)]
    kinds = [e['kind'] for e in events]
    assert kinds == ['accel', 'brake']
    acc, brk = events
    assert acc['lidar'] == pytest.approx(3.0, rel=0.12) and not acc['slipped']
    assert brk['lidar'] == pytest.approx(-4.0, rel=0.12) and brk['slipped']
    s = at.summarize(events)
    assert s['accel']['suggest'] == pytest.approx(math.floor(0.9 * acc['lidar'] * 4) / 4)
    assert s['brake']['rate'] is None and s['brake']['slip_rate'] == pytest.approx(4.0, rel=0.12)


@pytest.mark.parametrize('axis, sign', [(1, -1.0), (0, 1.0)])
def test_the_imu_axis_is_found(axis, sign):
    _, _, acc = drive(PROFILE)
    t = acc[:, 0]
    rng = np.random.default_rng(1)
    xyz = rng.normal(0, 0.02, (len(t), 3))
    xyz[:, 2] += 1.0                                    # gravity, in g
    xyz[:, axis] += sign * acc[:, 1] / 9.81
    found = at.imu_axis(t, xyz, t, acc[:, 1])
    assert found[0] == axis and found[1] == sign and abs(found[2]) > 0.9
    assert found[3] == pytest.approx(9.81)


def test_parallel_walls_only_are_not_seen():
    """Two long walls and nothing ahead or behind: along-track motion cannot be seen."""
    src = np.array([(x, s * 1.5) for s in (-1, 1) for x in np.arange(-5, 8, 0.03)])   # wall by wall
    _, seen = at.icp(src, src.copy(), (0.1, 0.0, 0.0))
    assert not seen


def test_short_blind_stretch_is_bridged_at_the_lidar_speed():
    """A few scans the lidar could not pin down, while the wheels were locked (their steps 0):
    redone at the lidar speed either side, and counted as seen. A long one stays unseen."""
    ts = np.arange(0, 2, 0.025)
    true_v = 4.0 - 3.0 * ts                               # braking at 3 m/s^2
    step = true_v[1:] * 0.025
    seen = np.ones(len(ts), bool)
    seen[30:36] = False                                   # 0.15 s blind, wheels locked
    step[29:35] = 0.0
    dist = np.concatenate([[0.0], np.cumsum(step)])
    _, out, out_seen = at.bridge(ts, dist, seen)
    assert out_seen.all()
    truth = np.concatenate([[0.0], np.cumsum(true_v[1:] * 0.025)])
    assert np.abs(out - truth).max() < 0.01
    seen[40:60] = False                                   # 0.5 s: too long to guess
    _, _, out_seen = at.bridge(ts, dist, seen)
    assert not out_seen[40:60].any()
