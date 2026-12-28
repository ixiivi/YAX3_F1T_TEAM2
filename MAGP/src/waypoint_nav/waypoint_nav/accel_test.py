#!/usr/bin/env python3
"""What the car really does when it speeds up and brakes hard, from a recorded bag.

    ros2 run waypoint_nav accel_test [bag dir] [--from S] [--to S] [--no-plot]
    (default: the newest bag under ~/MAGP/MAGP/bags)

The reference is the lidar: each scan is matched to a key scan a little behind it (point-to-line
ICP, the wheel speed only as the first guess), so the speed it gives does not care about the wheels spinning or
locking. Against it, per speed-up / braking event:

  lidar     the car's real rate (speed change over the event, and its sharpest 0.2 s)
  wheel     what the wheel speed (/odom) says: below the lidar while braking = locked wheels,
            above it while speeding up = spinning
  IMU       the accelerometer along the car; which IMU axis that is (and its sign) is found
            here by matching each axis to the lidar rate, so the VESC can sit any way round
  current   the motor current (VESC), negative = braking

Events: the lidar rate beyond +-1.5 m/s^2 for at least 0.25 s and 0.8 m/s of speed. Suggested
limits: 90% of the median rate of the events that kept the wheels rolling (a locked or spinning
event says what is too much, not what works).

Recorded by the control panel's recording (BAG_TOPICS) or record_bag.sh: /scan /odom
/sensors/imu/raw /sensors/core. Drive straight: the scans must see something ahead or behind
(a wall, a corner, objects), not only two parallel walls, or the along-track motion cannot be
told from them (flagged as 'not seen' and left out). Nobody walking next to or ahead of the car
in view, above all ahead of it: a person moving with the car looks like a wall standing still.
"""
import argparse
import glob
import math
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

LASER_X = 0.267          # [m] laser ahead of base_link
MAX_RANGE = 10.0         # [m] scan points beyond this are left out (sparse, noisy)
EVENT_RATE = 1.5         # [m/s^2] beyond this the car is speeding up / braking hard
EVENT_TIME = 0.25        # [s] at least this long
EVENT_DV = 0.8           # [m/s] and at least this much speed change
X_SHARE = 0.08           # along-x share of a match's information below this = not seen
MAX_GAP = 0.25           # [s] shorter stretches not seen are bridged at the lidar speed
KEY_DIST = 0.5           # [m] a new key scan after this much travel
SLIP = 0.3               # [m/s] wheel speed this far from the lidar speed = slipping
SAFETY = 0.9
G = 9.81


# ---------- bag ----------
def newest_bag(root):
    metas = glob.glob(os.path.join(root, '**', 'metadata.yaml'), recursive=True)
    return os.path.dirname(max(metas, key=os.path.getmtime)) if metas else None


def read_bag(path):
    """{'scan': [(t, ranges, angle_min, angle_increment)], 'odom': (t, v), 'imu': (t, xyz in the
    message's units), 'core': (t, current, duty)}; t in seconds from the bag start."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    msg_type = {}
    for name in ('/scan', '/odom', '/sensors/imu/raw', '/sensors/core'):
        try:
            msg_type[name] = get_message(types[name])
        except (KeyError, ModuleNotFoundError, AttributeError, ValueError):
            pass   # not recorded, or its package (vesc_msgs) not sourced
    out = {'scan': [], 'odom': [], 'imu': [], 'core': []}
    t0 = None
    while reader.has_next():
        name, data, stamp = reader.read_next()
        if name not in msg_type:
            continue
        t0 = stamp if t0 is None else t0
        t = (stamp - t0) * 1e-9
        m = deserialize_message(data, msg_type[name])
        if name == '/scan':      # the driver's stamp: steadier than the recording time
            t = (m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec - t0) * 1e-9
            out['scan'].append((t, np.asarray(m.ranges, dtype=float), m.angle_min, m.angle_increment))
        elif name == '/odom':
            out['odom'].append((t, m.twist.twist.linear.x))
        elif name == '/sensors/imu/raw':
            a = m.linear_acceleration
            out['imu'].append((t, a.x, a.y, a.z))
        else:
            out['core'].append((t, m.state.current_motor, m.state.duty_cycle))
    for k in ('odom', 'imu', 'core'):
        out[k] = np.array(out[k], dtype=float).reshape(-1, {'odom': 2, 'imu': 4, 'core': 3}[k])
    return out


# ---------- lidar motion ----------
def scan_points(ranges, angle_min, inc, max_range=MAX_RANGE):
    """Scan returns as points in base_link, in scan order."""
    a = angle_min + inc * np.arange(len(ranges))
    ok = np.isfinite(ranges) & (ranges > 0.05) & (ranges < max_range)
    return np.c_[ranges[ok] * np.cos(a[ok]) + LASER_X, ranges[ok] * np.sin(a[ok])]


def normals(p, half=3, max_extent=0.25):
    """Unit normals of a scan: a line fitted (PCA) through each point and its `half` neighbours
    either side in scan order. NaN where those points are too spread out (a gap, an edge) or
    do not lie on a line."""
    n = np.full_like(p, np.nan)
    k = 2 * half + 1
    if len(p) < k:
        return n
    win = np.lib.stride_tricks.sliding_window_view(p, (k, 2))[:, 0]      # (N-2h, k, 2)
    c = win - win.mean(1, keepdims=True)
    sxx, syy, sxy = (c[..., 0] ** 2).sum(1), (c[..., 1] ** 2).sum(1), (c[..., 0] * c[..., 1]).sum(1)
    tr, det = sxx + syy, sxx * syy - sxy ** 2
    root = np.sqrt(np.maximum(tr * tr / 4 - det, 0.0))
    lo, hi = tr / 2 - root, tr / 2 + root                                 # eigenvalues
    ang = 0.5 * np.arctan2(2 * sxy, sxx - syy)                            # line direction
    ok = (np.hypot(*(win[:, -1] - win[:, 0]).T) < max_extent) & (lo < 0.1 * hi)
    n[half:-half][ok] = np.c_[-np.sin(ang[ok]), np.cos(ang[ok])]
    return n


def icp(src, tgt, guess=(0.0, 0.0, 0.0), iters=40, tree=None, tgt_n=None):
    """Pose (x, y, yaw) of the src scan's frame in the tgt scan's frame, point-to-line.
    Returns (pose, seen): seen False when the along-x motion is not pinned down by the scans
    (only walls parallel to x), or too few points matched."""
    tree = tree or cKDTree(tgt)
    tgt_n = normals(tgt) if tgt_n is None else tgt_n
    x, y, th = guess
    for k in range(iters):
        c, s = math.cos(th), math.sin(th)
        q = np.c_[c * src[:, 0] - s * src[:, 1] + x, s * src[:, 0] + c * src[:, 1] + y]
        d, j = tree.query(q, distance_upper_bound=0.3 if k < 5 else 0.1)
        ok = np.isfinite(d)
        ok[ok] &= np.isfinite(tgt_n[j[ok], 0])
        if ok.sum() < 30:
            return (x, y, th), False
        n, qq, tt = tgt_n[j[ok]], q[ok], tgt[j[ok]]
        r = ((qq - tt) * n).sum(1)
        dq = np.c_[-(qq[:, 1] - y), qq[:, 0] - x]          # d(point)/d(yaw)
        J = np.c_[n, (dq * n).sum(1)]
        w = 1.0 / np.maximum(1.0, np.abs(r) / 0.02)          # Huber
        H = J.T @ (J * w[:, None])
        step = -np.linalg.solve(H + 1e-9 * np.eye(3), J.T @ (r * w))
        x, y, th = x + step[0], y + step[1], th + step[2]
        if abs(step[0]) + abs(step[1]) < 1e-5 and abs(step[2]) < 1e-6:
            break
    # how well the scans pin down the along-x motion: the x-information left once the yaw is
    # solved for, per unit of total weight (i.e. how much of the matched surface faces along
    # the car). Walls along the car, even slightly tilted, leave little; a wall or boxes ahead
    # give plenty. On real bags, below X_SHARE the answer depended on the first guess by
    # 0.1 m; above it, by 1 mm.
    try:
        x_share = 1.0 / np.linalg.inv(H)[0, 0] / float(w.sum())
    except np.linalg.LinAlgError:
        x_share = 0.0
    return (x, y, th), x_share >= X_SHARE


def _compose(a, b):
    x, y, th = a
    c, s = math.cos(th), math.sin(th)
    return (x + c * b[0] - s * b[1], y + s * b[0] + c * b[1], th + b[2])


def _inverse(a):
    x, y, th = a
    c, s = math.cos(th), math.sin(th)
    return (-c * x - s * y, s * x - c * y, -th)


def lidar_track(scans, odom=None, current=None, key_dist=KEY_DIST):
    """Times, distance travelled along the car (signed) and 'seen' flags. Each scan is matched
    to a key scan (a new key every `key_dist` m), not to the scan before it: matching scan to
    scan adds up a small bias every 25 ms, matching to a key does not. The wheel speed (odom)
    only gives each match its first guess. While the wheels stand still with no motor current
    the car is taken to be standing (no matching, so long idle bags go fast)."""
    def at_t(arr, t, col=1):
        return float(np.interp(t, arr[:, 0], arr[:, col])) if arr is not None and len(arr) else 0.0

    ts, dist, seen = [scans[0][0]], [0.0], [True]
    key = scan_points(*scans[0][1:])
    key_tree, key_n = cKDTree(key), normals(key)
    pose = (0.0, 0.0, 0.0)            # this scan in the key scan's frame
    for t, ranges, a0, inc in scans[1:]:
        dt = t - ts[-1]
        v0 = at_t(odom, t)
        standing = (abs(v0) < 0.02 and current is not None and len(current)
                    and abs(at_t(current, t)) < 0.5)
        ts.append(t)
        if standing:
            dist.append(dist[-1])
            seen.append(True)
            continue
        cur = scan_points(ranges, a0, inc)
        guess = _compose(pose, (v0 * dt, 0.0, 0.0))
        found, ok = icp(cur, key, guess, tree=key_tree, tgt_n=key_n)
        step = _compose(_inverse(pose), found) if ok else (v0 * dt, 0.0, 0.0)
        dist.append(dist[-1] + step[0])
        seen.append(ok)
        pose = found if ok else guess
        if not ok or math.hypot(pose[0], pose[1]) > key_dist or abs(pose[2]) > 0.3:
            key, key_tree, key_n = cur, cKDTree(cur), normals(cur)
            pose = (0.0, 0.0, 0.0)
    return bridge(np.array(ts), np.array(dist), np.array(seen))


def bridge(ts, dist, seen, max_gap=MAX_GAP, side=3):
    """Short stretches the lidar could not pin down (up to max_gap s): their steps came from
    the wheels, which may be locked or spinning just then. Redo them at the lidar speed of the
    seen steps either side (linear between the two), and count them as seen."""
    if len(ts) < 2:
        return ts, dist, seen
    step, dt = np.diff(dist), np.diff(ts)
    ok = seen[1:].copy()                      # step k ends at scan k+1
    out_seen = seen.copy()
    k = 0
    while k < len(ok):
        if ok[k]:
            k += 1
            continue
        e = k
        while e < len(ok) and not ok[e]:
            e += 1
        before, after = np.arange(max(0, k - side), k), np.arange(e, min(len(ok), e + side))
        if (k >= side and e + side <= len(ok) and ok[before].all() and ok[after].all()
                and ts[e] - ts[k] <= max_gap):
            v0 = step[before].sum() / dt[before].sum()
            v1 = step[after].sum() / dt[after].sum()
            mid = 0.5 * (ts[k:e] + ts[k + 1:e + 1])
            frac = (mid - ts[k]) / max(ts[e] - ts[k], 1e-9)
            step[k:e] = (v0 + (v1 - v0) * frac) * dt[k:e]
            out_seen[k + 1:e + 1] = True
        k = e
    return ts, np.concatenate([[dist[0]], dist[0] + np.cumsum(step)]), out_seen


def rates(t, dist, hz=40.0, window=0.15):
    """Speed and acceleration on an even time grid from the distance travelled: local
    quadratic fits over `window` seconds (Savitzky-Golay)."""
    from scipy.signal import savgol_filter
    grid = np.arange(t[0], t[-1], 1.0 / hz)
    s = np.interp(grid, t, dist)
    n = max(5, int(round(window * hz)) | 1)
    v = savgol_filter(s, n, 2, deriv=1, delta=1.0 / hz)
    a = savgol_filter(s, 2 * n + 1, 2, deriv=2, delta=1.0 / hz)
    return grid, v, a


# ---------- events ----------
def find_events(t, v, a, rate=EVENT_RATE, min_time=EVENT_TIME, min_dv=EVENT_DV):
    """[(kind, i0, i1)]: runs of a beyond +rate ('accel') or -rate ('brake')."""
    out = []
    for kind, mask in (('accel', a > rate), ('brake', a < -rate)):
        edges = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
        for i0, i1 in zip(edges[::2], edges[1::2] - 1):
            if t[i1] - t[i0] >= min_time and abs(v[i1] - v[i0]) >= min_dv:
                out.append((kind, int(i0), int(i1)))
    return sorted(out, key=lambda e: e[1])


def imu_axis(t_imu, xyz, t, a):
    """(axis index 0/1, sign, correlation, scale to m/s^2) of the IMU axis along the car: the one
    that follows the lidar rate best (the gravity axis left out). Units: g when the gravity
    axis reads about 1, else m/s^2."""
    if not len(t_imu):
        return None
    g_axis = int(np.argmax(np.abs(xyz.mean(0))))
    scale = G if abs(xyz[:, g_axis].mean()) < 3.0 else 1.0
    best = None
    for ax in range(3):
        if ax == g_axis:
            continue
        f = np.interp(t, t_imu, np.convolve(xyz[:, ax], np.ones(5) / 5, 'same'))
        if np.std(f) < 1e-9 or np.std(a) < 1e-9:
            continue
        c = float(np.corrcoef(f, a)[0, 1])
        if best is None or abs(c) > abs(best[2]):
            best = (ax, 1.0 if c > 0 else -1.0, c, scale)
    return best


def event_stats(kind, i0, i1, t, v, a, wheel_v, imu_a, current):
    dur = t[i1] - t[i0]
    mean = (v[i1] - v[i0]) / dur
    k = max(1, int(round(0.2 / (t[1] - t[0]))))
    peak = (min if kind == 'brake' else max)(
        (v[j + k] - v[j]) / (t[j + k] - t[j]) for j in range(i0, max(i0 + 1, i1 - k + 1)))
    gap = wheel_v[i0:i1 + 1] - v[i0:i1 + 1]
    slip = float(-gap.min() if kind == 'brake' else gap.max())       # >0 = locked / spinning
    wheel = (wheel_v[i1] - wheel_v[i0]) / dur
    return {'kind': kind, 't': t[i0], 'dur': dur, 'v0': v[i0], 'v1': v[i1], 'lidar': mean,
            'peak': peak, 'wheel': wheel, 'imu': float(np.mean(imu_a[i0:i1 + 1])) if imu_a is not None else math.nan,
            'slip': slip, 'slipped': slip > SLIP,
            'current': float((current[i0:i1 + 1].min() if kind == 'brake' else current[i0:i1 + 1].max()))
            if current is not None else math.nan}


def summarize(events):
    """{'brake'/'accel': {'n', 'n_slip', 'rate' (median |rate| of the clean ones), 'suggest'}}."""
    out = {}
    for kind in ('brake', 'accel'):
        ev = [e for e in events if e['kind'] == kind]
        clean = [abs(e['lidar']) for e in ev if not e['slipped']]
        rate = float(np.median(clean)) if clean else None
        out[kind] = {'n': len(ev), 'n_slip': sum(e['slipped'] for e in ev), 'rate': rate,
                     'suggest': math.floor(SAFETY * rate * 4) / 4 if rate else None,
                     'slip_rate': min((abs(e['lidar']) for e in ev if e['slipped']), default=None)}
    return out


# ---------- report ----------
def analyse(bag, t_from=None, t_to=None):
    d = read_bag(bag)
    scans = [s for s in d['scan'] if (t_from is None or s[0] >= t_from) and (t_to is None or s[0] <= t_to)]
    if len(scans) < 20:
        raise SystemExit(f'스캔이 {len(scans)}개뿐이에요 (/scan이 녹화됐는지, --from/--to 범위 확인)')
    odom = d['odom']
    ts, dist, seen = lidar_track(scans, odom, d['core'][:, :2] if len(d['core']) else None)
    t, v, a = rates(ts, dist)
    seen_t = np.interp(t, ts, seen.astype(float)) > 0.99
    wheel_v = np.interp(t, odom[:, 0], odom[:, 1]) if len(odom) else np.full_like(t, np.nan)
    axis = imu_axis(d['imu'][:, 0], d['imu'][:, 1:], t[seen_t], a[seen_t]) if len(d['imu']) else None
    imu_a = None
    if axis:
        ax, sign, _, scale = axis
        imu_a = np.interp(t, d['imu'][:, 0], np.convolve(d['imu'][:, 1 + ax], np.ones(5) / 5, 'same')) * sign * scale
        # a tilted VESC reads part of gravity along the car: take off what it reads standing
        standing = np.abs(wheel_v) < 0.02
        imu_a -= np.median(imu_a[standing] if standing.sum() > 20 else imu_a)
    current = np.interp(t, d['core'][:, 0], d['core'][:, 1]) if len(d['core']) else None
    events = []
    for kind, i0, i1 in find_events(t, v, a):
        if seen_t[i0:i1 + 1].all():
            events.append(event_stats(kind, i0, i1, t, v, a, wheel_v, imu_a, current))
    return {'t': t, 'v': v, 'a': a, 'wheel_v': wheel_v, 'imu_a': imu_a, 'current': current,
            'seen': seen_t, 'axis': axis, 'events': events, 'summary': summarize(events),
            'unseen': float(1.0 - seen.mean())}


def _num(x, width, digits):
    """Signed number, or '-' when not recorded."""
    return f'{x:+{width}.{digits}f}' if x is not None and np.isfinite(x) else '-'.rjust(width)


def report(res, bag):
    lines = [f'bag: {bag}']
    if res['unseen'] > 0.2:
        lines.append(f'주의: 스캔 {res["unseen"]:.0%}에서 앞뒤 움직임을 못 잡았어요 (평행한 벽만 보임). 그 구간은 빠져요')
    if res['axis']:
        ax, sign, c, _ = res['axis']
        lines.append(f'IMU 앞뒤 축: {"+" if sign > 0 else "-"}{"xyz"[ax]} (라이다 가속도와 상관 {abs(c):.2f})')
    lines.append('')
    lines.append(' 종류   시각   속도 m/s     라이다  0.2s최대  바퀴   IMU   미끄러짐  모터전류')
    for e in res['events']:
        lines.append(f'{"감속" if e["kind"] == "brake" else "가속"} {e["t"]:6.1f}s  {e["v0"]:4.1f}→{e["v1"]:4.1f}  '
                     f'{e["lidar"]:+6.1f}  {e["peak"]:+6.1f}  {e["wheel"]:+5.1f} {_num(e["imu"], 5, 1)}  '
                     f'{e["slip"]:+5.2f}{" 잠김" if e["slipped"] and e["kind"] == "brake" else " 헛돎" if e["slipped"] else "    "}'
                     f'  {_num(e["current"], 6, 1)} A')
    if not res['events']:
        lines.append('  (가속/감속 이벤트 없음: ±1.5 m/s² 이상, 0.25초, 0.8 m/s 이상)')
    lines.append('')
    s = res['summary']
    for kind, name, key in (('brake', '감속', 'stop_decel / 경로 abrake'), ('accel', '가속', 'accel / 경로 alon')):
        x = s[kind]
        if x['rate'] is None:
            lines.append(f'{name}: 바퀴가 안 미끄러진 이벤트가 없어요 ({x["n"]}개 중 {x["n_slip"]}개 미끄러짐)')
            continue
        txt = (f'{name}: 안 미끄러진 이벤트 {x["n"] - x["n_slip"]}개, 중앙값 {x["rate"]:.1f} m/s² '
               f'→ 추천 {key} {x["suggest"]:.2f}')
        if x['slip_rate']:
            txt += f' (미끄러진 이벤트는 {x["slip_rate"]:.1f} m/s²부터)'
        lines.append(txt)
    return '\n'.join(lines)


def plot(res, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = res['t']
    fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    ax[0].plot(t, res['v'], label='lidar (real)')
    ax[0].plot(t, res['wheel_v'], label='wheel (/odom)', alpha=0.7)
    ax[0].set_ylabel('speed [m/s]')
    ax[1].plot(t, res['a'], label='lidar')
    if res['imu_a'] is not None:
        ax[1].plot(t, res['imu_a'], label='IMU', alpha=0.6)
    ax[1].set_ylabel('accel [m/s²]')
    if res['current'] is not None:
        ax[2].plot(t, res['current'], color='tab:red')
    ax[2].set_ylabel('motor current [A]')
    ax[2].set_xlabel('time [s]')
    for e in res['events']:
        i = np.searchsorted(t, e['t'])
        for a_ in ax:
            a_.axvspan(t[i], t[i] + e['dur'], color='tab:green' if e['kind'] == 'accel' else 'tab:orange',
                       alpha=0.25 if not e['slipped'] else 0.5)
    unseen = ~res['seen']
    if unseen.any():
        ax[0].fill_between(t, 0, 1, where=unseen, transform=ax[0].get_xaxis_transform(),
                           color='grey', alpha=0.2, label='lidar blind along track')
    for a_ in ax[:2]:
        a_.legend(loc='upper right')
        a_.grid(alpha=0.3)
    ax[2].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def write_summary(res, path):
    """The summary as JSON beside the bag (the control panel offers its suggestions from it)."""
    import json
    try:
        with open(path, 'w') as f:
            json.dump(res['summary'], f, indent=1)
    except OSError:
        pass


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag', nargs='?')
    ap.add_argument('--from', dest='t_from', type=float)
    ap.add_argument('--to', dest='t_to', type=float)
    ap.add_argument('--no-plot', action='store_true')
    args = ap.parse_args(argv)
    bag = args.bag or newest_bag(os.path.expanduser('~/MAGP/MAGP/bags'))
    if not bag:
        print('bag이 없어요 (~/MAGP/MAGP/bags)')
        return 1
    res = analyse(bag, args.t_from, args.t_to)
    print(report(res, bag))
    write_summary(res, os.path.join(bag, 'accel_test.json'))
    if not args.no_plot:
        png = os.path.join(bag, 'accel_test.png')
        plot(res, png)
        print(f'\n그래프: {png}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
