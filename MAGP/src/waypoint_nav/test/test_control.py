"""Properties of the pure pursuit control math that must hold for left and right alike."""
import math

import numpy as np
import pytest


def arc_point(steer, s, wheelbase=0.33, lateral=0.0):
    """Point s metres along the arc driven with this steering (base_link frame), shifted
    `lateral` metres towards the turn centre."""
    k = math.tan(steer) / wheelbase
    if abs(k) < 1e-9:
        return s, lateral
    R = 1.0 / k
    r = R - lateral
    return r * math.sin(s / R), R - r * math.cos(s / R)


@pytest.mark.parametrize('steer', [0.0, 0.05, 0.2, 0.34, -0.05, -0.2, -0.34])
@pytest.mark.parametrize('s', [0.6, 1.0, 1.5])
def test_aeb_sees_a_point_on_the_arc(bare_pp, steer, s):
    bare_pp.scan_xy = np.array([arc_point(steer, s)])
    hit = bare_pp.arc_obstacle(steer, reach=2.0)
    assert hit is not None, f'AEB blind at steer {steer:+.2f}'
    # the body reaches a point on the arc a little before base_link's arc length says
    assert s - 0.04 <= hit <= s + 0.005


@pytest.mark.parametrize('steer', [0.1, 0.3])
def test_aeb_is_mirror_symmetric(bare_pp, steer):
    pts = np.array([arc_point(steer, s, lateral=d) for s in (0.7, 1.2) for d in (-0.2, 0.1)])
    bare_pp.scan_xy = pts
    left = bare_pp.arc_obstacle(steer, 2.0)
    bare_pp.scan_xy = pts * [1.0, -1.0]
    right = bare_pp.arc_obstacle(-steer, 2.0)
    assert left == pytest.approx(right)


@pytest.mark.parametrize('steer', [0.0, 0.2, -0.2])
def test_aeb_ignores_points_behind_and_beside(bare_pp, steer):
    bare_pp.scan_xy = np.array([[-0.5, 0.0], arc_point(steer, 1.0, lateral=0.5)])
    assert bare_pp.arc_obstacle(steer, 2.0) is None


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_pursuit_steers_towards_the_target(bare_pp, side):
    steer = bare_pp.pursuit_steer(0.0, 0.0, 0.0, 1.0, side * 0.3)
    assert math.copysign(1.0, steer) == side
    # the arc through the target has curvature 2*ly / d^2
    assert math.tan(steer) / 0.33 == pytest.approx(side * 2 * 0.3 / (1.0 + 0.09), rel=1e-3)


def test_ramp_never_commands_the_cogging_band(bare_pp):
    seen = []
    for target in [1.5] * 80 + [0.0] * 80 + [0.8] * 40 + [0.0] * 40:
        bare_pp.speed_cmd = bare_pp.ramp(target)
        seen.append(bare_pp.speed_cmd)
    seen = np.array(seen)
    assert not ((seen > 0.0) & (seen < bare_pp.min_speed - 1e-9)).any()
    assert seen.max() == pytest.approx(1.5)
    assert seen[-1] == 0.0


def test_ramp_respects_accel(bare_pp):
    bare_pp.speed_cmd = 0.5
    nxt = bare_pp.ramp(2.0)
    assert nxt - 0.5 == pytest.approx(bare_pp.accel * bare_pp.dt)


def test_aeb_ignores_a_wall_beside_the_front_corner(bare_pp):
    # a wall 3-8 cm outside the front corner, running along the car: turning away from it is free
    wall = np.array([[x, -(0.135 + 0.03)] for x in np.arange(0.0, 0.8, 0.01)])
    bare_pp.scan_xy = wall
    assert bare_pp.arc_obstacle(0.34, 0.42 + 0.5) is None
    # turning into it is not
    assert bare_pp.arc_obstacle(-0.34, 0.42 + 0.5) is not None


def test_escape_picks_the_free_steering_closest_to_the_wanted_one(bare_pp):
    # a wall corner 20 cm ahead reaching just under the right side of the car: left gets past it
    bare_pp.scan_xy = np.array([[0.62, y] for y in np.arange(-0.5, -0.12, 0.01)])
    assert bare_pp.arc_obstacle(0.0, 1.0) is not None
    alt = bare_pp.escape_steer(0.0, 0.42 + 0.3)
    assert alt is not None and alt > 0.0
    assert bare_pp.arc_obstacle(alt, 0.42 + 0.3) is None


def test_turn_speed_caps_full_lock_but_not_straight(bare_pp):
    bare_pp.gp = {'steer_alat': 4.0}.get
    full = bare_pp.turn_speed(0.34)          # radius about 0.93 m
    assert 1.8 < full < 2.1
    assert bare_pp.turn_speed(0.0) == float('inf')
    assert bare_pp.turn_speed(0.05) > 4.0


def test_full_throttle_and_full_brake_zones_change_only_the_ramp_rates(bare_pp, tmp_path):
    from waypoint_nav.path_tools import write_csv
    from waypoint_nav.pure_pursuit import load_zones
    pp = bare_pp
    params = {'boost_accel': 5.0, 'brake_decel': 4.0}
    pp.gp = params.get
    pp.speed_cmd = 2.0
    assert pp.ramp(5.0) == pytest.approx(2.0 + 1.5 * pp.dt)
    assert pp.ramp(5.0, 'boost') == pytest.approx(2.0 + 5.0 * pp.dt)
    assert pp.ramp(1.0, 'brake') == pytest.approx(2.0 - 4.0 * pp.dt)
    assert pp.ramp(1.0, 'boost') == pytest.approx(2.0 - 2.0 * pp.dt)
    # full throttle grows smoothly from accel at full lock to boost_accel at the centre
    steps = [(pp.ramp(5.0, 'boost', s) - 2.0) / pp.dt for s in np.linspace(pp.max_steer, 0.0, 9)]
    assert steps[0] == pytest.approx(1.5) and steps[-1] == pytest.approx(5.0)
    assert (np.diff(steps) > 0).all()
    assert steps[-1] - steps[-2] < steps[4] - steps[3]      # flat as it reaches the centre
    # a plain route has no zone column; a route with marks has one
    xy = np.column_stack([np.arange(5.0), np.zeros(5)])
    write_csv(tmp_path / 'a.csv', xy, np.ones(5))
    assert list(load_zones(tmp_path / 'a.csv')) == [''] * 5
    write_csv(tmp_path / 'b.csv', xy, np.ones(5), ['', 'boost', 'boost', 'brake', ''],
              ['', 'boost', '', '', ''])
    assert list(load_zones(tmp_path / 'b.csv')) == ['', 'boost', 'boost', 'brake', '']


def test_global_pose_is_carried_forward_by_odometry():
    from waypoint_nav.global_localize import carry_forward
    # found at (1, 2) facing +y; odometry says the car then drove 2 m straight on and turned 90 deg
    x, y, yaw = carry_forward((1.0, 2.0, math.pi / 2), (0.0, 0.0, 0.0), (2.0, 0.0, math.pi / 2))
    assert (x, y) == pytest.approx((1.0, 4.0)) and yaw == pytest.approx(math.pi)
    # odom frame rotated against the map: same motion in the car frame, same answer
    x, y, yaw = carry_forward((1.0, 2.0, math.pi / 2), (5.0, 5.0, math.pi), (3.0, 5.0, -math.pi / 2))
    assert (x, y) == pytest.approx((1.0, 4.0)) and yaw == pytest.approx(math.pi)


def _arc_obstacle_full(pp, steer, reach, step=0.02):
    """The AEB arc check before the swept-band prefilter (2026-12-24), as the reference."""
    travel = reach - pp.car_front
    p = pp.scan_xy
    hw, front, rear = pp.aeb_half_width, pp.car_front, pp.car_rear + 0.01
    p = p[np.hypot(p[:, 0], p[:, 1]) < reach + hw + 0.1]

    def inside(bx, by):
        return (bx > -rear) & (bx < front) & (np.abs(by) < hw)

    p = p[~inside(p[:, 0], p[:, 1])]
    if travel <= 0.0 or len(p) == 0:
        return None, np.empty((0, 2))
    k = math.tan(steer) / pp.wheelbase
    d = np.arange(step, travel + step * 0.5, step)
    if abs(k) < 1e-6:
        px, py, th = d, np.zeros_like(d), np.zeros_like(d)
    else:
        th = k * d
        px, py = np.sin(th) / k, (1.0 - np.cos(th)) / k
    c, s = np.cos(th)[:, None], np.sin(th)[:, None]
    dx, dy = p[None, :, 0] - px[:, None], p[None, :, 1] - py[:, None]
    hit = inside(c * dx + s * dy, -s * dx + c * dy)
    steps = hit.any(axis=1)
    if not steps.any():
        return None, np.empty((0, 2))
    first = int(np.argmax(steps))
    return float(front + d[first] - step), p[hit[first]]


def test_aeb_prefilter_finds_the_same_hits(bare_pp):
    rng = np.random.default_rng(7)
    for _ in range(300):
        n = int(rng.integers(1, 400))
        ang = rng.uniform(-2.4, 2.4, n)
        r = rng.uniform(0.05, 6.0, n)
        bare_pp.scan_xy = np.c_[r * np.cos(ang) + 0.267, r * np.sin(ang)]
        steer = float(rng.choice([0.0, 1e-7, rng.uniform(-0.34, 0.34)]))
        reach = float(rng.uniform(0.3, 5.0))
        want, want_pts = _arc_obstacle_full(bare_pp, steer, reach)
        got = bare_pp.arc_obstacle(steer, reach)
        assert got == want, (steer, reach)
        if want is not None:
            key = lambda a: sorted(map(tuple, np.round(a, 9)))
            assert key(bare_pp.aeb_hit_pts) == key(want_pts)


def _brake_pp(pp, decel=4.0):
    pp.gp = lambda name: {'aeb_brake_decel': decel}[name]
    pp.sent = []
    pp.drive = lambda v, st: pp.sent.append((v, st))
    return pp


def test_aeb_slows_down_by_speed_control_when_that_stops_in_time(bare_pp):
    pp = _brake_pp(bare_pp)
    pp.speed_cmd, pp.odom_v = 4.4, 4.5
    # 3 m past the bumper: 4.5 * 0.15 + 4.5^2 / 8 = 3.21 m needed > 3.0 -> full brake
    assert not pp.aeb_slow_down(0.05, pp.car_front + 3.0)
    # 4 m: enough at 4 m/s^2 -> ramp down from the lower of command and wheel speed, steering kept
    assert pp.aeb_slow_down(0.05, pp.car_front + 4.0)
    assert pp.sent[-1] == (pytest.approx(4.4 - 4.0 * pp.dt), 0.05)
    assert pp.speed_cmd == pytest.approx(4.4 - 4.0 * pp.dt)


def test_aeb_slow_down_hands_over_to_the_full_brake(bare_pp):
    pp = _brake_pp(bare_pp)
    pp.speed_cmd = pp.odom_v = 0.52           # near walking pace: brake current
    assert not pp.aeb_slow_down(0.0, pp.car_front + 3.0)
    pp.speed_cmd = pp.odom_v = 3.0
    assert not _brake_pp(pp, decel=0.0).aeb_slow_down(0.0, pp.car_front + 3.0)   # switched off


def test_aeb_slow_down_never_stops_later_than_it_promised(bare_pp):
    """Brake cycle by cycle against a fixed obstacle with the car decelerating at the assumed
    rate: it keeps ramping only while that still stops in front of the obstacle."""
    pp = _brake_pp(bare_pp)
    v, gap = 4.5, 3.6
    pp.speed_cmd = pp.odom_v = v
    while pp.aeb_slow_down(0.0, pp.car_front + pp.aeb_base + gap):
        v = pp.speed_cmd
        pp.odom_v = v
        gap -= v * pp.dt
        assert gap > 0.0
    assert v * pp.aeb_delay + v * v / 8.0 <= gap + 1e-9 or v <= pp.min_speed + 4.0 * pp.dt


@pytest.mark.parametrize('decel, want', [(4.0, 4.4 - 4.0 / 40), (0.0, 1.2)])
def test_aeb_escape_slows_down_at_the_aeb_rate(bare_pp, decel, want):
    """An obstacle 3 m straight ahead at 4.4 m/s: the escape steers round it and comes down to
    the escape speed at aeb_brake_decel, not in one step (0 = the old one-step drop)."""
    pp = bare_pp
    params = {'aeb_escape': True, 'aeb_escape_speed': 1.2, 'aeb_escape_fit': 0.7,
              'aeb_escape_dist': 0.5, 'escape_keep_speed': False, 'aeb_brake_decel': decel,
              'boost_steer_alat': 8.0, 'steer_alat': 12.0}
    pp.gp = params.__getitem__
    pp.fit, pp.speed_cmd, pp.odom_v = 1.0, 4.4, 4.4
    pp.sent = []
    pp.drive = lambda v, st: pp.sent.append((v, st))
    pp.record_trail = lambda: None
    pp.scan_xy = np.array([[0.42 + 3.0 + dx, dy] for dx in (0.0, 0.05) for dy in (-0.05, 0.0, 0.05)])
    hit = pp.arc_obstacle(0.0, pp.aeb_reach(4.4))
    assert hit is not None
    pp.aeb_stop(0.0, hit, 0.0, 0.0, 0.0)
    assert pp.speed_cmd == pytest.approx(want)
    assert pp.sent and pp.sent[-1][1] != 0.0          # steered round it
