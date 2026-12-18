#!/usr/bin/env python3
"""MPPI drive controller node: the same inputs and outputs as waypoint_nav pure_pursuit, so the
panel can run either one.

  in:  TF map->odom (AMCL or any localization) and odom->base_link, /odom (speed),
       /pure_pursuit/command ('go' / 'stop' / 'estop', the panel's buttons)
  out: /drive (AckermannDriveStamped), /pure_pursuit/status (text for the panel),
       /mppi/path (the planned path, for RViz), a run log CSV like pure_pursuit's

SKELETON (2026-12-18): no obstacle handling, no AEB and no recovery yet. A safety layer that
checks /drive against the scan (planned: ieee_safety) must come before racing with others.

  ros2 run ieee_mppi mppi_controller --ros-args -p waypoint_file:=... -p map_yaml:=... \
      -p max_speed:=3.0 -p device:=cuda
"""
import math
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ieee_mppi.mppi_core import MPPI, MPPIParams, TrackGrids, nearest_index
from waypoint_nav.pure_pursuit import load_waypoints, yaw_from_quat
from waypoint_nav.run_log import RunLog
from waypoint_nav.scan_match import MapMatcher


class MPPIController(Node):
    def __init__(self):
        super().__init__('mppi_controller')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        wp_file, map_yaml = p('waypoint_file', ''), p('map_yaml', '')
        if not wp_file or not map_yaml:
            raise SystemExit('waypoint_file and map_yaml are required')
        self.device = p('device', 'cuda')
        self.rate = p('rate', 40.0)
        self.autostart = p('autostart', False)
        self.pose_timeout = p('pose_timeout', 0.5)
        self.amcl_silent_max = p('amcl_silent_max', 1.5)
        defaults = MPPIParams()
        params = MPPIParams(**{f: p(f, getattr(defaults, f)) for f in defaults.__dataclass_fields__})

        self.xy, self.v_ref = load_waypoints(wp_file)
        grids = TrackGrids(MapMatcher(map_yaml), self.xy, self.v_ref)
        try:
            self.mppi = MPPI(grids, params, device=self.device)
        except Exception as e:  # noqa: BLE001 - no CUDA: CPU, slower
            self.get_logger().warn(f'MPPI on {self.device} failed ({e}); using the CPU')
            self.mppi = MPPI(grids, params, device='cpu')
        self.get_logger().info(
            f'MPPI {params.samples} samples x {params.horizon} steps of {params.dt} s on '
            f'{self.mppi.dev}; {len(self.xy)} waypoints from {wp_file}')

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.v = 0.0
        self.odom_seen, self.tf_last = 0.0, None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/pure_pursuit/command', self.on_command, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, p('drive_topic', '/drive'), 10)
        self.status_pub = self.create_publisher(String, '/pure_pursuit/status', 10)
        self.path_pub = self.create_publisher(Path, '/mppi/path', 10)
        self.run_log = RunLog(p('run_log_dir', '~/MAGP/MAGP/runs'), self.get_logger().warn)

        self.running = self.autostart
        self.steer = 0.0
        self.mo_stamp, self.mo_seen = None, time.monotonic()
        self.status = 'paused'
        self.row = {}
        self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(0.2, lambda: self.status_pub.publish(String(data=self.status)))

    # ---------- inputs ----------
    def on_odom(self, msg):
        self.v = msg.twist.twist.linear.x
        self.odom_seen = time.monotonic()

    def speed_from_tf(self, ox, oy, oyaw):
        """Speed from the odom->base_link motion, when no /odom topic comes (the sim's fake
        car only sends TF). Forward motion counts positive."""
        now = time.monotonic()
        last, self.tf_last = self.tf_last, (now, ox, oy)
        if last is None or now - last[0] < 1e-3:
            return
        dx, dy = ox - last[1], oy - last[2]
        v = (dx * math.cos(oyaw) + dy * math.sin(oyaw)) / (now - last[0])
        self.v += 0.3 * (v - self.v)

    def on_command(self, msg):
        if msg.data == 'go':
            self.running = True
            self.mppi.reset()
        elif msg.data in ('stop', 'estop'):
            self.running = False
            self.drive(0.0, 0.0)

    def pose(self):
        """AMCL's last map->odom on the newest odometry, as waypoint_nav map_pose does."""
        try:
            od = self.tf.lookup_transform('odom', 'base_link', Time())
            mo = self.tf.lookup_transform('map', 'odom', Time())
        except TransformException:
            return None
        age = (self.get_clock().now() - Time.from_msg(od.header.stamp)).nanoseconds * 1e-9
        if age > self.pose_timeout:
            return None
        now = time.monotonic()
        stamp = (mo.header.stamp.sec, mo.header.stamp.nanosec)
        if stamp != self.mo_stamp:
            self.mo_stamp, self.mo_seen = stamp, now
        if now - self.mo_seen > self.amcl_silent_max:
            return None
        ox, oy = od.transform.translation.x, od.transform.translation.y
        oyaw = yaw_from_quat(od.transform.rotation)
        if time.monotonic() - self.odom_seen > 0.5:
            self.speed_from_tf(ox, oy, oyaw)
        mx, my = mo.transform.translation.x, mo.transform.translation.y
        myaw = yaw_from_quat(mo.transform.rotation)
        c, s = math.cos(myaw), math.sin(myaw)
        return mx + c * ox - s * oy, my + s * ox + c * oy, myaw + oyaw

    # ---------- output ----------
    def drive(self, speed, steer):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.drive.speed, m.drive.steering_angle = float(speed), float(steer)
        self.drive_pub.publish(m)
        self.row.update(cmd_v=f'{speed:.3f}', cmd_steer=f'{steer:.3f}')

    def publish_path(self):
        path = self.mppi.last_rollout
        if path is None:
            return
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in path:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    # ---------- loop ----------
    def step(self):
        t0 = time.perf_counter()
        self.row = {'mode': 'drive', 'running': int(self.running), 'v_odom': f'{self.v:.3f}'}
        pose = self.pose()
        if pose is None:
            self.status = 'NO POSE (localization?)'
            self.drive(0.0, 0.0)
        elif not self.running:
            self.status = 'paused'
            self.drive(0.0, 0.0)
        else:
            x, y, yaw = pose
            steer, v_cmd, info = self.mppi.solve(x, y, yaw, self.v, self.steer)
            self.steer = steer
            self.drive(v_cmd, steer)
            self.publish_path()
            i = nearest_index(self.xy, x, y)
            ms = (time.perf_counter() - t0) * 1000.0
            self.status = (f'mppi v {v_cmd:.2f} st {steer:+.2f} i {i} {ms:.1f} ms '
                           f'eff {info["eff_samples"]:.0f} crash {info["crash_share"] * 100:.0f}%')
            self.row.update(x=f'{x:.3f}', y=f'{y:.3f}', yaw=f'{yaw:.3f}', i=i,
                            v_want=f'{min(self.v_ref[i], self.mppi.p.max_speed):.3f}',
                            v_limit='mppi')
        self.row.update(status=self.status,
                        loop_ms=f'{(time.perf_counter() - t0) * 1000.0:.2f}')
        if self.running or pose is not None:
            self.run_log.write(self.row)


def main():
    rclpy.init()
    node = MPPIController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.drive(0.0, 0.0)
            node.run_log.close()
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001 - shutting down anyway
            pass


if __name__ == '__main__':
    main()
