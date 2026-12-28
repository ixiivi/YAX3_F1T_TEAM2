"""The floor grip estimate finds the tyre limit from run rows and does not mistake plain
understeer below the limit for it."""
import math

import numpy as np
import pytest

from waypoint_nav.grip import estimate, read_runs, turn_samples

L = 0.33


def rows_for(grip, calib=1.1, v_max=5.0, understeer=0.03, seed=0, slow=True, bias=2.44):
    """Run rows of a car whose tyres hold `grip` m/s^2: below that it turns a little less than
    asked (understeer grows with speed), above it a_lat stays at grip (3% noise). The wheels
    turn the car `calib` x what tan(steer) / L says; each steering is held for three rows
    (steady); the log holds the raw gyro (bias `bias` deg/s, reading 1.3% low), with standing
    rows to find the bias from."""
    rng = np.random.default_rng(seed)
    rows = []
    speeds = list(np.linspace(0.6, 1.4, 6)) * 4 if slow else []
    speeds += list(rng.uniform(1.5, v_max, 400))
    for v in speeds:
        st = float(rng.uniform(0.1, 0.34)) * rng.choice([-1, 1])
        ask = v * v * math.tan(st) / L
        got = math.copysign(min(calib * abs(ask) / (1 + understeer * v * v), grip), ask)
        got *= 1 + rng.normal(0, 0.03)
        for _ in range(3):
            rows.append({'running': '1', 'v_odom': f'{v:.3f}', 'cmd_steer': f'{st:.4f}',
                         'wz': f'{math.degrees(got / v) / 1.0133 + bias:.3f}'})
    rows += [{'running': '0', 'v_odom': '0.0', 'cmd_steer': '0', 'wz': f'{bias + rng.normal(0, 0.2):.3f}'}
             for _ in range(30)]
    return rows


@pytest.mark.parametrize('grip', [4.0, 5.0, 7.5])
def test_finds_the_tyre_limit(grip):
    res = estimate(rows_for(grip, v_max=6.0))
    assert res['grip'] == pytest.approx(grip, rel=0.08)
    assert res['suggest'] <= 0.9 * res['grip'] + 1e-9
    assert res['suggest'] % 0.25 == pytest.approx(0.0)


def test_plain_understeer_below_the_limit_is_no_limit():
    """A fast car that never reached its limit (grip 20): no grip value, only a lower bound."""
    res = estimate(rows_for(20.0, v_max=3.0, understeer=0.03))
    assert res['grip'] is None and res['suggest'] is None
    assert res['lower_bound'] is not None and res['lower_bound'] < 20.0


@pytest.mark.parametrize('calib, bias', [(1.0, 0.0), (1.12, 2.44), (1.07, -3.0)])
def test_steering_calibration_and_gyro_bias_are_taken_out(calib, bias):
    res = estimate(rows_for(5.0, calib=calib, v_max=6.0, seed=3, bias=bias))
    assert res['calib'] == pytest.approx(calib / 1.03, rel=0.02)   # the model understeers 3% at 1 m/s
    assert res['bias'] == pytest.approx(bias, abs=0.1)
    assert res['grip'] == pytest.approx(5.0, rel=0.08)


def test_slow_runs_alone_say_so():
    rows = [r for r in rows_for(5.0) if float(r['v_odom']) < 1.5]
    res = estimate(rows)
    assert res['grip'] is None and res['n_turn'] == 0


def test_only_held_steering_and_driving_rows_count():
    rows = [{'running': '1', 'v_odom': '3', 'cmd_steer': s, 'wz': '50'} for s in ('0.1', '0.3', '0.1')]
    assert turn_samples(rows) == []                       # steering still moving
    rows = [{'running': '0', 'v_odom': '3', 'cmd_steer': '0.2', 'wz': '50'}] * 3
    assert turn_samples(rows) == []                       # not driving


def test_files_do_not_join(tmp_path):
    for k, st in enumerate(('0.2', '0.3')):
        (tmp_path / f'{k}.csv').write_text('running,v_odom,cmd_steer,wz\n' + f'1,3,{st},50\n' * 2)
    rows = read_runs(sorted(tmp_path.glob('*.csv')))
    assert turn_samples(rows) == []                       # two rows each: never three held in a row
