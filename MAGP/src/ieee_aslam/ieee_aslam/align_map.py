"""Find where a Cartographer map sits on our slam_toolbox map, so both can share one "map" frame.

usage: ros2 run ieee_aslam align_map <maps>/<name>.yaml <cartographer.pbstream>

Writes <maps>/carto/<name>.yaml (a sub-folder, so map lists that glob maps/*.yaml do not show it):
    pbstream: the .pbstream, relative to that file
    x, y, yaw: pose of Cartographer's map frame (carto_map) in our map frame
    map_origin, map_size: of <name>.yaml when aligned, so a map remade under the same name is
                          caught (the launch refuses a stale alignment)
The localisation launch reads it and publishes the static transform map -> carto_map.

Method: the walls of the Cartographer map (rendered with cartographer_pbstream_to_ros_map) are
rotated in 2 degree steps and slid over the slam_toolbox walls with an FFT correlation; the best
few are refined with Nelder-Mead on the mean distance to the nearest wall.
"""
import argparse
import datetime
import math
import os
import subprocess
import sys
import tempfile

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import minimize


def load_grid(map_yaml, occupied_below=50):
    with open(map_yaml) as f:
        meta = yaml.safe_load(f)
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), img_path)
    img = np.array(Image.open(img_path).convert('L'))
    return img < occupied_below, float(meta['resolution']), [float(v) for v in meta['origin'][:2]]


def wall_points(occ, res, origin):
    """World (x, y) of the centres of occupied cells (row 0 is the top of the image)."""
    v, u = np.nonzero(occ)
    h = occ.shape[0]
    return np.stack([origin[0] + (u + 0.5) * res, origin[1] + (h - 1 - v + 0.5) * res], axis=1)


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class Target:
    """Distance-to-wall lookup on the target map (the slam_toolbox one)."""

    def __init__(self, occ, res, origin):
        self.res, self.origin, self.h = res, origin, occ.shape[0]
        self.dist = distance_transform_edt(~occ) * res
        self.points = wall_points(occ, res, origin)

    def distance(self, p):
        u = (p[:, 0] - self.origin[0]) / self.res - 0.5
        v = self.h - 1 - ((p[:, 1] - self.origin[1]) / self.res - 0.5)
        return map_coordinates(self.dist, [v, u], order=1, mode='constant', cval=1.0)


def coarse_candidates(src, tgt_pts, cell=0.1, yaw_step_deg=2.0, keep=4):
    """FFT correlation of rotated source walls against the blurred target walls."""
    t_min = tgt_pts.min(0) - 1.0
    t_shape = np.ceil((tgt_pts.max(0) + 1.0 - t_min) / cell).astype(int) + 1   # (nx, ny)
    occ = np.zeros((t_shape[1], t_shape[0]), bool)
    ij = ((tgt_pts - t_min) / cell).astype(int)
    occ[ij[:, 1], ij[:, 0]] = True
    d = distance_transform_edt(~occ) * cell
    T = np.exp(-0.5 * (d / 0.15) ** 2)
    centre = src.mean(0)
    src0 = src - centre
    L = int(np.ceil(2 * np.linalg.norm(src0, axis=1).max() / cell)) + 3
    N = (T.shape[0] + L, T.shape[1] + L)
    FT = np.fft.rfft2(T, N)
    out = []
    for yaw in np.radians(np.arange(0.0, 360.0, yaw_step_deg)):
        ps = src0 @ rot(yaw).T
        s_min = ps.min(0)
        k = ((ps - s_min) / cell).astype(int)
        S = np.zeros((L, L))
        np.add.at(S, (k[:, 1], k[:, 0]), 1.0)
        corr = np.fft.irfft2(FT * np.conj(np.fft.rfft2(S, N)), N)
        dy, dx = np.unravel_index(np.argmax(corr), corr.shape)
        if dy >= T.shape[0]:
            dy -= N[0]
        if dx >= T.shape[1]:
            dx -= N[1]
        t = t_min + np.array([dx, dy]) * cell - s_min          # p_map = R (p - centre) + t
        t = t - rot(yaw) @ centre                                # -> p_map = R p + t
        out.append((corr.max() / len(src), float(t[0]), float(t[1]), float(yaw)))
    out.sort(reverse=True)
    picked = []
    for c in out:          # distinct candidates only
        if all(abs((c[3] - p[3] + math.pi) % (2 * math.pi) - math.pi) > math.radians(10)
               or math.hypot(c[1] - p[1], c[2] - p[2]) > 0.5 for p in picked):
            picked.append(c)
        if len(picked) == keep:
            break
    return picked


def refine(src, target, x, y, yaw, cap=0.3):
    def cost(q):
        p = src @ rot(q[2]).T + q[:2]
        return float(np.minimum(target.distance(p), cap).mean())
    init = np.array([x, y, yaw])
    simplex = np.array([init, init + [0.1, 0, 0], init + [0, 0.1, 0], init + [0, 0, math.radians(1.5)]])
    r = minimize(cost, init, method='Nelder-Mead',
                 options={'initial_simplex': simplex, 'xatol': 1e-4, 'fatol': 1e-6, 'maxiter': 2000})
    q = r.x
    d = target.distance(src @ rot(q[2]).T + q[:2])
    return {'x': float(q[0]), 'y': float(q[1]),
            'yaw': float((q[2] + math.pi) % (2 * math.pi) - math.pi),
            'mean_dist': float(np.minimum(d, cap).mean()), 'inliers': float((d < 0.1).mean())}


def align(src_pts, target, max_points=4000, seed=0):
    """Pose (x, y, yaw) that puts src_pts onto the target walls, best first, plus the runner-up."""
    rng = np.random.default_rng(seed)
    if len(src_pts) > max_points:
        src_pts = src_pts[rng.choice(len(src_pts), max_points, replace=False)]
    cands = coarse_candidates(src_pts, target.points)
    fits = sorted((refine(src_pts, target, c[1], c[2], c[3]) for c in cands),
                  key=lambda f: f['mean_dist'])
    distinct = []          # coarse candidates often refine to the same pose: keep one of each
    for f in fits:
        if all(math.hypot(f['x'] - g['x'], f['y'] - g['y']) > 0.3
               or abs((f['yaw'] - g['yaw'] + math.pi) % (2 * math.pi) - math.pi) > math.radians(3)
               for g in distinct):
            distinct.append(f)
    return distinct


def carto_file(map_yaml):
    """Where the alignment of <maps>/<name>.yaml lives: <maps>/carto/<name>.yaml."""
    d, base = os.path.split(os.path.abspath(map_yaml))
    return os.path.join(d, 'carto', base)


def map_signature(map_yaml):
    """Origin and image size: they change when a map is remade, not when it is edited."""
    with open(map_yaml) as f:
        meta = yaml.safe_load(f)
    img = meta['image']
    if not os.path.isabs(img):
        img = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), img)
    w, h = Image.open(img).size
    return [round(float(v), 4) for v in meta['origin'][:2]], [int(w), int(h)]


def render_pbstream(pbstream, workdir, res):
    stem = os.path.join(workdir, 'carto')
    exe = '/opt/ros/humble/lib/cartographer_ros/cartographer_pbstream_to_ros_map'
    subprocess.run([exe, f'-pbstream_filename={pbstream}', f'-map_filestem={stem}',
                    f'-resolution={res}'], check=True, capture_output=True)
    return stem + '.yaml'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('map_yaml', help='slam_toolbox map (.yaml) the routes are drawn on')
    ap.add_argument('pbstream', help='Cartographer state saved by save_carto_map.sh')
    args = ap.parse_args()
    map_yaml, pbstream = os.path.abspath(args.map_yaml), os.path.abspath(args.pbstream)
    occ, res, origin = load_grid(map_yaml)
    target = Target(occ, res, origin)
    with tempfile.TemporaryDirectory() as tmp:
        cy = render_pbstream(pbstream, tmp, res)
        # Cartographer: free 254, unknown ~205, occupied dark; keep the clearly occupied cells
        c_occ, c_res, c_origin = load_grid(cy, occupied_below=100)
    src = wall_points(c_occ, c_res, c_origin)
    if len(src) < 50:
        sys.exit(f'only {len(src)} wall cells in {pbstream}: is it the right file?')
    fits = align(src, target)
    best = fits[0]
    print(f"carto_map in map: x {best['x']:.3f} y {best['y']:.3f} yaw {math.degrees(best['yaw']):.2f} deg")
    print(f"walls: mean distance {best['mean_dist'] * 100:.1f} cm, {best['inliers'] * 100:.0f}% within 10 cm")
    if len(fits) > 1:
        r = fits[1]
        print(f"runner-up: x {r['x']:.2f} y {r['y']:.2f} yaw {math.degrees(r['yaw']):.1f} deg, "
              f"{r['mean_dist'] * 100:.1f} cm, {r['inliers'] * 100:.0f}%")
        if r['inliers'] > best['inliers'] - 0.05:
            print('WARNING: the runner-up fits almost as well (symmetric track?). Check in RViz.')
    if best['inliers'] < 0.6:
        print('WARNING: under 60% of the walls match. Different track layout or a bad map?')
    out = carto_file(map_yaml)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    rel = os.path.relpath(pbstream, os.path.dirname(out))
    origin, size = map_signature(map_yaml)
    with open(out, 'w') as f:
        f.write(f'# made by ieee_aslam align_map, {datetime.datetime.now():%Y-%m-%d %H:%M}\n'
                f'# pose of Cartographer\'s map frame (carto_map) in this map\'s frame\n')
        yaml.safe_dump({'pbstream': rel, 'x': round(best['x'], 4), 'y': round(best['y'], 4),
                        'yaw': round(best['yaw'], 5),
                        'mean_wall_dist_cm': round(best['mean_dist'] * 100, 2),
                        'inliers': round(best['inliers'], 3),
                        'map_origin': origin, 'map_size': size}, f, sort_keys=False)
    print(f'saved {out}')


if __name__ == '__main__':
    main()
