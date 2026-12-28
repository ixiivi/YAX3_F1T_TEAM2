#!/usr/bin/env python3
"""Floor grip (the most lateral acceleration the tyres hold) from pure_pursuit run records.

In a corner the car turns as the steering asks until the front tyres saturate; past that,
asking for more (more steering, more speed) no longer turns it harder. Per steady turning row:

  a_lat = v * yaw rate           what the car did (wheel speed x IMU gyro; the gyro z axis does
                                 not care how the VESC is turned on the car). The log holds the
                                 raw gyro: its bias comes off (median while standing) and it is
                                 scaled as vesc_to_odom does (reads 1.3% low)
  a_ask = v^2 * tan(steer) / L   what the steering asked for, times the low-speed ratio
                                 a_lat / a_ask (the wheels turn the car 7-12% more than
                                 tan(steer) / L says, 2026-12-22)

Grip g = the upper edge (90th percentile) of a_lat over the rows that asked for at least
1.4 g, found by iterating from the edge of all rows. Rows asking for less are left out: below
the limit the car also turns less than asked (plain understeer) and would pull g down; the
rubber race floor of 2026-11-15 read 3.2-5.6 that way, though a_lat there kept rising with what
was asked, up to 7-8. With too few rows asking that much, only a lower bound is known.

Logged a_lat by what was asked (median, 2026-11/12): map 1222 levels off at 4.0-4.8 from
4 m/s^2 asked (the car slid wide at 4.7 m/s with steer_alat 12, route 8), DLAB at 4.0-4.5, the
rubber floor rose to 6-7.7. This estimate: 1222 5.1, DLAB 4.7, rubber 7.6.

    ros2 run waypoint_nav grip_estimate [run.csv ...]    (default: today's runs)
"""
import csv
import glob
import math
import os
import sys
import time

import numpy as np

WHEELBASE = 0.33
MIN_V = 1.5            # [m/s] slower turns are only used to calibrate the ratio
MIN_STEER = 0.08       # [rad] straighter than this the ratio is noise
STEADY_STEER = 0.05    # [rad] steering change to the next / previous row (10 Hz) at most
OVER = 1.4             # rows asking for at least OVER x grip show the limit
EDGE = 90              # [percentile] of their a_lat = the grip
MIN_ROWS = 20          # such rows needed for a grip value
SAFETY = 0.9           # suggested car corner limit = SAFETY x grip, in 0.25 steps
GYRO_SCALE = 1.0133    # raw gyro reads this much low (vesc.yaml imu_gyro_scale / (pi/180))
MIN_STILL = 20         # standing rows needed for the gyro bias, else none taken off


def _num(row, key):
    try:
        return float(row[key])
    except (KeyError, TypeError, ValueError):
        return math.nan


def gyro_bias(rows):
    """Raw gyro reading while standing [deg/s] (the car cannot turn then), 0 if too few."""
    still = [_num(r, 'wz') for r in rows if abs(_num(r, 'v_odom')) < 0.02]
    still = [w for w in still if math.isfinite(w)]
    return float(np.median(still)) if len(still) >= MIN_STILL else 0.0


def turn_samples(rows, wheelbase=WHEELBASE, bias=None):
    """(v, a_lat, a_ask) of every steady turning row while driving, a_ask not calibrated."""
    bias = gyro_bias(rows) if bias is None else bias
    out = []
    for i in range(1, len(rows) - 1):
        r = rows[i]
        if r.get('running') != '1':
            continue
        v, st, wz = _num(r, 'v_odom'), _num(r, 'cmd_steer'), _num(r, 'wz')
        if not (math.isfinite(v) and math.isfinite(st) and math.isfinite(wz)):
            continue
        if v < 0.5 or abs(st) < MIN_STEER:
            continue
        # steering held: the servo has caught up, the yaw rate belongs to this steering
        if any(rows[j].get('running') != '1' or abs(st - _num(rows[j], 'cmd_steer')) > STEADY_STEER
               for j in (i - 1, i + 1)):
            continue
        a_ask = v * v * math.tan(st) / wheelbase
        a_lat = v * math.radians(wz - bias) * GYRO_SCALE
        if a_ask * a_lat <= 0.0:          # turning the other way: a transient
            continue
        out.append((v, abs(a_lat), abs(a_ask)))
    return out


def estimate(rows, wheelbase=WHEELBASE):
    """Grip from run rows: a dict with grip [m/s^2] or None, lower_bound (highest a_lat seen,
    95th percentile) or None, suggest (car corner limit) or None, n_turn, n_limit (rows that
    asked for OVER x grip), calib, bias (gyro, deg/s), why (Korean, for the panel)."""
    bias = gyro_bias(rows)
    s = turn_samples(rows, wheelbase, bias)
    slow = [a / k for v, a, k in s if v < MIN_V]
    calib = float(np.median(slow)) if len(slow) >= 10 else 1.0
    fast = np.array([(a, k * calib) for v, a, k in s if v >= MIN_V]).reshape(-1, 2)
    res = {'grip': None, 'lower_bound': None, 'suggest': None, 'n_turn': len(fast),
           'n_limit': 0, 'calib': calib, 'bias': bias}
    if not len(fast):
        res['why'] = '1.5 m/s 이상으로 코너를 돈 기록이 없어요'
        return res
    lower = float(np.percentile(fast[:, 0], 95))
    res['lower_bound'] = lower
    g, seen = float(np.percentile(fast[:, 0], EDGE)), []
    for _ in range(30):
        m = fast[:, 1] >= OVER * g
        if m.sum() < MIN_ROWS:
            g = None
            break
        g_new = float(np.percentile(fast[m, 0], EDGE))
        if abs(g_new - g) < 0.02 or any(abs(g_new - x) < 1e-9 for x in seen):
            g = (g + g_new) / 2.0 if abs(g_new - g) >= 0.02 else g_new   # converged or cycling
            break
        seen.append(g)
        g = g_new
    if g is None:
        res['why'] = (f'코너 {len(fast)}개 샘플 중 타이어 한계까지 간 게 거의 없어서 한계를 못 정해요. '
                      f'{lower:.1f} m/s²까지는 돌았어요 (그립은 그 이상). 더 빠르게 코너를 돌아 보세요')
        return res
    res['grip'] = g
    res['n_limit'] = int((fast[:, 1] >= OVER * g).sum())
    res['suggest'] = math.floor(SAFETY * g * 4.0) / 4.0
    res['why'] = (f'코너 {len(fast)}개 샘플 중 {res["n_limit"]}개가 조향으로 {OVER * g:.1f} m/s² 이상을 '
                  f'요구했는데, 실제로는 {g:.1f} m/s²에서 더 안 올라갔어요 (타이어 한계)')
    return res


def read_runs(paths):
    rows = []
    for p in paths:
        with open(p, newline='') as f:
            rows.extend(csv.DictReader(f))
        rows.append({})                    # a gap between files: no steadiness across them
    return rows


def todays_runs(runs_dir, day=None):
    day = day or time.strftime('%Y%m%d')
    return sorted(glob.glob(os.path.join(runs_dir, f'{day}_*.csv')))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    runs = os.path.expanduser('~/MAGP/MAGP/runs')
    paths = argv or todays_runs(runs)
    if not paths:              # none today: the latest day with records
        days = sorted({os.path.basename(p)[:8] for p in glob.glob(os.path.join(runs, '2*_*.csv'))})
        paths = todays_runs(runs, days[-1]) if days else []
        if paths:
            print(f'오늘 기록이 없어서 {days[-1]} 기록으로 계산해요')
    if not paths:
        print('주행 기록이 없어요 (runs/)')
        return 1
    res = estimate(read_runs(paths))
    print(f'{len(paths)}개 주행 기록, 저속 보정 {res["calib"]:.2f}, 자이로 영점 {res["bias"]:+.2f} deg/s')
    print(res['why'])
    if res['suggest'] is not None:
        print(f'바닥 그립 약 {res["grip"]:.1f} m/s² → 차 코너 한계(steer_alat) 추천 {res["suggest"]:.2f}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
