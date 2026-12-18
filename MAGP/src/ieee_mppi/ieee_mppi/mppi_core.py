"""MPPI (Model Predictive Path Integral) for the car, without ROS.

Each solve: K control sequences (steering, acceleration) over H steps are drawn around the
last plan, every one is rolled out with a kinematic bicycle model, scored, and the plan becomes
the cost-weighted average. Everything runs as tensors on `device` (the Jetson GPU with 'cuda').

The scores use grids made once from the saved map and the route CSV:
  wall    distance to the nearest map wall         (waypoint_nav MapMatcher's field)
  route   distance to the route line, and the index of the nearest waypoint there
so a rollout step costs a few gathers, the same trick as the GPU pose search.

Costs per step (weights in MPPIParams):
  w_track * d_route^2            stay near the racing line
  w_speed * (v - v_ref)^2        drive the route CSV speed there (capped by max_speed)
  w_wall  * relu(clear - d_wall)^2   keep off the walls
  w_crash if d_wall < car_radius     a rollout that hits a wall is out
  w_dsteer * (steer change)^2    smooth steering
"""
import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt


@dataclass
class MPPIParams:
    samples: int = 1024          # K rollouts per solve
    horizon: int = 30            # H steps
    dt: float = 0.05             # [s] per step -> 1.5 s look-ahead
    lam: float = 1.0             # temperature: lower = follow the best rollouts more closely
    sigma_steer: float = 0.12    # [rad] sampling noise
    sigma_accel: float = 2.0     # [m/s^2]
    wheelbase: float = 0.33
    max_steer: float = 0.34
    accel_max: float = 6.0       # [m/s^2]
    decel_max: float = 3.3       # [m/s^2] the car locks its wheels above this
    max_speed: float = 6.0
    car_radius: float = 0.20     # [m] a rollout closer than this to a wall crashed
    car_front: float = 0.42      # [m] front bumper ahead of base_link (rear axle): checked too,
                                 # the nose ran into walls with the axle still 0.45 m off (sim)
    clear: float = 0.40          # [m] wall distance below which the wall cost grows
    w_track: float = 8.0
    w_speed: float = 1.0
    w_wall: float = 40.0
    w_crash: float = 1000.0
    w_dsteer: float = 2.0
    cmd_lead: float = 0.15       # [s] the speed command is the plan's speed this far ahead


class TrackGrids:
    """Wall distance, route distance and nearest-waypoint grids of one map and route."""

    def __init__(self, matcher, route_xy, route_v):
        self.res, self.ox, self.oy = matcher.res, matcher.ox, matcher.oy
        self.h, self.w = matcher.h, matcher.w
        self.wall = matcher.dist.astype(np.float32)
        # the route drawn densely into the grid, then a distance transform from it
        seg = np.vstack([route_xy, route_xy[:1]])
        pts, idx = [], []
        for i in range(len(route_xy)):
            a, b = seg[i], seg[i + 1]
            n = max(2, int(np.hypot(*(b - a)) / (self.res * 0.5)) + 1)
            t = np.linspace(0.0, 1.0, n, endpoint=False)[:, None]
            pts.append(a + t * (b - a))
            idx.append(np.full(n, i))
        pts, idx = np.vstack(pts), np.concatenate(idx)
        u = ((pts[:, 0] - self.ox) / self.res).astype(int)
        v = self.h - 1 - ((pts[:, 1] - self.oy) / self.res).astype(int)
        ok = (u >= 0) & (u < self.w) & (v >= 0) & (v < self.h)
        on = np.zeros((self.h, self.w), bool)
        wp = np.zeros((self.h, self.w), np.int64)
        on[v[ok], u[ok]] = True
        wp[v[ok], u[ok]] = idx[ok]
        d, (iv, iu) = distance_transform_edt(~on, return_indices=True)
        self.route_dist = (d * self.res).astype(np.float32)
        self.route_idx = wp[iv, iu]
        self.route_v = np.asarray(route_v, dtype=np.float32)


class MPPI:
    def __init__(self, grids, params=None, device='cpu', seed=0, use_graph=True):
        import torch
        self.t = torch
        self.p = params or MPPIParams()
        self.g = grids
        self.dev = torch.device(device)
        f = torch.float32
        self.wall = torch.as_tensor(grids.wall, dtype=f, device=self.dev).reshape(-1)
        self.rdist = torch.as_tensor(grids.route_dist, dtype=f, device=self.dev).reshape(-1)
        self.ridx = torch.as_tensor(grids.route_idx, device=self.dev).reshape(-1)
        self.rv = torch.as_tensor(grids.route_v, dtype=f, device=self.dev)
        self.gen = torch.Generator(device=self.dev).manual_seed(seed)
        self.sigma = torch.tensor([self.p.sigma_steer, self.p.sigma_accel], device=self.dev)
        self.use_graph = self.dev.type == 'cuda' and use_graph
        self.graph = None
        self.reset()

    def reset(self):
        self.plan = self.t.zeros((self.p.horizon, 2), device=self.dev)   # (steer, accel)
        self.last_rollout = None

    def _cells(self, x, y):
        t, g = self.t, self.g
        u = ((x - g.ox) / g.res).to(t.int64)
        v = g.h - 1 - ((y - g.oy) / g.res).to(t.int64)
        ins = (u >= 0) & (u < g.w) & (v >= 0) & (v < g.h)
        flat = v.clamp(0, g.h - 1) * g.w + u.clamp(0, g.w - 1)
        return flat, ins

    def _rollout(self, state, plan, noise):
        """Pure tensor work (no host syncs), so it can be captured in a CUDA graph.
        state: (5,) x, y, yaw, v, steer_now. Returns cost (K,), path x/y (K,H), applied noise."""
        t, p = self.t, self.p
        K, H = p.samples, p.horizon
        u = plan[None] + noise
        st_all = u[..., 0].clamp(-p.max_steer, p.max_steer)
        ac_all = u[..., 1].clamp(-p.decel_max, p.accel_max)
        applied = t.stack([st_all, ac_all], -1) - plan[None]
        X = state[0].expand(K).clone()
        Y = state[1].expand(K).clone()
        TH = state[2].expand(K).clone()
        V = state[3].expand(K).clone()
        prev = state[4].expand(K).clone()
        cost = t.zeros(K, device=self.dev)
        xs, ys = [], []
        zero = t.zeros((), device=self.dev)
        far = t.full((), 5.0, device=self.dev)
        for k in range(H):
            st, ac = st_all[:, k], ac_all[:, k]
            V = (V + ac * p.dt).clamp(0.0, p.max_speed)
            X = X + V * t.cos(TH) * p.dt
            Y = Y + V * t.sin(TH) * p.dt
            TH = TH + V / p.wheelbase * t.tan(st) * p.dt
            flat, ins = self._cells(X, Y)
            fflat, fins = self._cells(X + p.car_front * t.cos(TH), Y + p.car_front * t.sin(TH))
            d_wall = t.minimum(t.where(ins, self.wall.take(flat), zero),
                               t.where(fins, self.wall.take(fflat), zero))
            d_route = t.where(ins, self.rdist.take(flat), far)
            v_ref = self.rv.take(self.ridx.take(flat)).clamp(max=p.max_speed)
            cost = (cost + p.w_track * d_route ** 2 + p.w_speed * (V - v_ref) ** 2
                    + p.w_wall * t.relu(p.clear - d_wall) ** 2
                    + p.w_crash * (d_wall < p.car_radius).float()
                    + p.w_dsteer * (st - prev) ** 2)
            prev = st
            xs.append(X)
            ys.append(Y)
        return cost, t.stack(xs, 1), t.stack(ys, 1), applied

    def _graph_rollout(self, state, plan, noise):
        """_rollout replayed from a CUDA graph: one launch instead of ~750 small kernels
        (85-100 ms -> a few ms on the Orin, 2026-12-18). Captured on first use."""
        t = self.t
        if self.graph is None:
            self.g_state, self.g_plan, self.g_noise = state.clone(), plan.clone(), noise.clone()
            side = t.cuda.Stream()
            side.wait_stream(t.cuda.current_stream())
            with t.cuda.stream(side):                 # warm-up outside the capture
                for _ in range(2):
                    self._rollout(self.g_state, self.g_plan, self.g_noise)
            t.cuda.current_stream().wait_stream(side)
            self.graph = t.cuda.CUDAGraph()
            with t.cuda.graph(self.graph):
                self.g_out = self._rollout(self.g_state, self.g_plan, self.g_noise)
        self.g_state.copy_(state)
        self.g_plan.copy_(plan)
        self.g_noise.copy_(noise)
        self.graph.replay()
        return self.g_out

    def solve(self, x, y, yaw, v, steer_now=0.0):
        """One MPPI step from the car's state. Returns (steer, speed_cmd, info)."""
        t, p = self.t, self.p
        K, H = p.samples, p.horizon
        if v < 0.3:
            # standing: braking cannot go below 0 m/s, so every braking sample scores the same and
            # a braking plan never leaves itself (the car stood 37 s in the sim, 2026-12-18)
            self.plan[:, 1].clamp_(min=0.0)
        noise = t.randn((K, H, 2), generator=self.gen, device=self.dev) * self.sigma
        state = t.tensor([x, y, yaw, v, steer_now], dtype=t.float32, device=self.dev)
        if self.use_graph:
            cost, px, py, applied = self._graph_rollout(state, self.plan, noise)
        else:
            cost, px, py, applied = self._rollout(state, self.plan, noise)
        best = cost.min()
        w = t.exp(-(cost - best) / p.lam)
        w = w / w.sum()
        self.plan = self.plan + (w[:, None, None] * applied).sum(0)
        n = max(1, int(round(p.cmd_lead / p.dt)))
        mean_path = t.stack([(px * w[:, None]).sum(0), (py * w[:, None]).sum(0)], 1)
        # one host sync for everything the caller needs
        head = t.cat([self.plan[0, :1], self.plan[:n, 1].sum().reshape(1), best.reshape(1),
                      cost.mean().reshape(1), (1.0 / (w ** 2).sum()).reshape(1),
                      (cost >= p.w_crash).float().mean().reshape(1)]).cpu().numpy()
        self.last_rollout = mean_path.cpu().numpy()
        steer = float(head[0])
        v_cmd = float(min(max(v + float(head[1]) * p.dt, 0.0), p.max_speed))
        info = {'cost_min': float(head[2]), 'cost_mean': float(head[3]),
                'eff_samples': float(head[4]), 'crash_share': float(head[5])}
        # warm start: drop the first step, repeat the last
        self.plan = t.cat([self.plan[1:], self.plan[-1:]], 0)
        return steer, v_cmd, info


def nearest_index(route_xy, x, y):
    return int(np.argmin(np.hypot(route_xy[:, 0] - x, route_xy[:, 1] - y)))


def heading_of(route_xy, i):
    j = (i + 1) % len(route_xy)
    k = (i - 1) % len(route_xy)
    return math.atan2(route_xy[j, 1] - route_xy[k, 1], route_xy[j, 0] - route_xy[k, 0])
