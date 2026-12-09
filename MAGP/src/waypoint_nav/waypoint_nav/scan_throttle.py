#!/usr/bin/env python3
"""Pass on every `every`-th LiDAR scan from /scan to /scan_amcl (40 Hz -> 10 Hz with 4).

Only AMCL listens to /scan_amcl (amcl_ultra.yaml), so it computes 4x less often; pure_pursuit,
AEB and the relocalization keep the full 40 Hz /scan. Odometry carries the pose between AMCL
updates, as it already does between scans.
  ros2 run waypoint_nav scan_throttle --ros-args -p every:=4
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanThrottle(Node):
    def __init__(self):
        super().__init__('scan_throttle')
        self.every = max(1, int(self.declare_parameter('every', 4).value))
        self.n = 0
        self.pub = self.create_publisher(LaserScan, '/scan_amcl', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'/scan -> /scan_amcl, every {self.every}th scan')

    def on_scan(self, msg):
        self.n += 1
        if self.n >= self.every:
            self.n = 0
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanThrottle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:    # a second Ctrl-C while shutting down
            pass


if __name__ == '__main__':
    main()
