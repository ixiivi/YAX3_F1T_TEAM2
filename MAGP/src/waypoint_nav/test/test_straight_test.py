"""The straight-line test drive: it fits the speed to the space ahead, speeds up, brakes for the
right reason and always stops short of what is ahead."""
import math

import numpy as np
import pytest

from waypoint_nav import straight_test as st


def scan_with_wall(dist_from_front, side=1.0):
    """Ranges of a scan seeing a wall across the path `dist_from_front` ahead of the bumper and
    walls `side` m beside the car."""
    ang = np.linspace(-2.356, 2.356, 1081)
    inc = ang[1] - ang[0]
    wall_x = st.CAR_FRONT + dist_from_front - st.LASER_X        # from the laser
    side_y = st.HALF_WIDTH + side
    with np.errstate(divide='ignore'):
        r_front = np.where(np.cos(ang) > 1e-6, wall_x / np.cos(ang), np.inf)
        r_side = np.where(np.abs(np.sin(ang)) > 1e-6, side_y / np.abs(np.sin(ang)), np.inf)
    return np.minimum(r_front, r_side), float(ang[0]), float(inc)


def test_clearances():
    ahead, side = st.clearances(*scan_with_wall(3.0, side=0.5))
    assert ahead == pytest.approx(3.0, abs=0.01)
    assert side == pytest.approx(0.5, abs=0.01)
    ahead, _ = st.clearances(np.full(1081, np.inf), -2.356, 4.712 / 1080)
    assert ahead == pytest.approx(st.SCAN_MAX - st.CAR_FRONT)


def test_fit_speed_fits_the_space():
    args = dict(hold=0.3, accel_guess=2.5, safe_decel=2.5, delay=0.15, margin=1.0)
    assert st.fit_speed(100.0, 3.0, **args) == 3.0
    v = st.fit_speed(6.0, 5.0, **args)
    assert 1.0 < v < 5.0
    need = v * v / 5 + v * 0.45 + v * v / 5 + 1.0
    assert need == pytest.approx(6.0, abs=1e-6)
    assert st.fit_speed(0.8, 3.0, **args) == 0.0


def simulate(run, wall, accel=5.0, brake=4.5, ramp_follow=6.0, dt=0.02, t_end=20.0, side=1.0):
    """A car on a straight: speeds up at `accel` at most, brakes at `brake` when asked for 0,
    follows a slower command at up to `ramp_follow`. Returns (gap left, run, speeds)."""
    t, x, v, out = 0.0, 0.0, 0.0, []
    while t < t_end and run.phase not in ('done', 'abort'):
        cmd, steer = run.step(t, v, 0.0, x, wall - x, side)
        assert abs(steer) <= st.MAX_STEER
        if cmd > v:
            v = min(cmd, v + accel * dt)
        elif cmd == 0.0:
            v = max(0.0, v - brake * dt)
        else:
            v = max(cmd, v - ramp_follow * dt)
        x += v * dt
        t += dt
        out.append((t, cmd, v))
        assert x < wall, 'hit the wall'
    return wall - x, run, np.array(out)


def test_reaches_target_and_brakes_full():
    gap, run, out = simulate(st.StraightRun(3.0), wall=30.0)
    assert run.phase == 'done'
    assert out[:, 2].max() == pytest.approx(3.0, abs=0.01)
    assert '목표 속도' in run.why
    assert out[out[:, 0] < 2.0, 1].max() == 0.0          # nothing during the countdown
    brake_rows = out[out[:, 0] > [e[0] for e in run.events if e[1] == 'brake'][0] + 0.02]
    assert (brake_rows[:, 1] == 0.0).all()                # full brake: speed 0 asked for


def test_ramp_brake_follows_its_rate():
    run = st.StraightRun(4.0, brake_decel=3.0)
    gap, run, out = simulate(run, wall=40.0)
    assert run.phase == 'done'
    t_b = [e[0] for e in run.events if e[1] == 'brake'][0]
    rows = out[(out[:, 0] > t_b + 0.1) & (out[:, 1] > 0)]
    slope = np.diff(rows[:, 1]) / np.diff(rows[:, 0])
    assert slope.mean() == pytest.approx(-3.0, abs=0.05)


@pytest.mark.parametrize('brake', [4.5, 2.6])
def test_short_space_brakes_early_and_stops_short(brake):
    """Asked for more than fits: the planned speed is lowered, and even a weak brake stops in
    front of the wall."""
    wall = 6.0
    v = st.fit_speed(wall, 5.0, 0.3, 2.5, 2.5, 0.15, 1.0)
    gap, run, out = simulate(st.StraightRun(v), wall=wall, brake=brake)
    assert run.phase == 'done'
    assert gap > 0.3


def test_wall_appearing_ahead_triggers_brake():
    """Something moves into the path while speeding up: it brakes early for it."""
    run = st.StraightRun(5.0)
    t, x, v, wall = 0.0, 0.0, 0.0, 50.0
    while run.phase not in ('done', 'abort') and t < 20:
        if t >= 3.0 and wall == 50.0:
            wall = x + 4.0                                  # 1 s into the speed-up
        cmd, _ = run.step(t, v, 0.0, x, wall - x, 1.0)
        v = min(cmd, v + 5 * 0.02) if cmd > v else max(0.0, v - 4.5 * 0.02) if cmd == 0 else cmd
        x += v * 0.02
        t += 0.02
        assert x < wall
    assert '앞 공간' in run.why


def test_side_wall_and_max_dist():
    _, run, _ = simulate(st.StraightRun(3.0), wall=50.0, side=0.05)
    assert '옆 벽' in run.why
    _, run, _ = simulate(st.StraightRun(5.0, max_dist=3.0), wall=50.0)
    assert '3.0 m 주행' in run.why


def test_heading_hold_steers_back():
    run = st.StraightRun(3.0, countdown=0.0)
    run.step(0.0, 0.0, 0.2, 0.0, 20.0, 1.0)                # heading at the start: 0.2
    _, steer = run.step(0.02, 1.0, 0.25, 0.0, 20.0, 1.0)   # drifted left
    assert steer < 0
    _, steer = run.step(0.04, 1.0, 0.2 - 1.0, 0.0, 20.0, 1.0)
    assert steer == pytest.approx(st.MAX_STEER)


def test_abort_stops():
    run = st.StraightRun(3.0, countdown=0.0)
    run.step(0.0, 0.0, 0.0, 0.0, 20.0, 1.0)
    run.abort(0.1, '끊김')
    assert run.step(0.12, 2.0, 0.0, 0.5, 20.0, 1.0) == (0.0, 0.0)
    assert run.phase == 'abort'


def test_wrap():
    assert st.wrap(math.pi + 0.1) == pytest.approx(-math.pi + 0.1)
