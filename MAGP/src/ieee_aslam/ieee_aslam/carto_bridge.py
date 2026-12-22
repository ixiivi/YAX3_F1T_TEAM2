"""Make Cartographer look like AMCL to the rest of the stack.

- /tracked_pose (carto_map frame) -> /amcl_pose (map frame): pure_pursuit reads it for its
  localisation checks and the run log.
- /initialpose (map frame, from RViz "2D Pose Estimate", global_localize or pure_pursuit's
  relocalisation) -> finish the running localisation trajectory and start a new one at that pose.
- /request_nomotion_update: answered and ignored (AMCL-only service pure_pursuit calls).

The map -> carto_map transform comes from TF (a static transform the launch file publishes).
"""
import math

import rclpy
from cartographer_ros_msgs.msg import TrajectoryStates
from cartographer_ros_msgs.srv import FinishTrajectory, GetTrajectoryStates, StartTrajectory
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """a * b for 2D poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class CartoBridge(Node):
    def __init__(self):
        super().__init__('carto_bridge')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.carto_frame = p('carto_frame', 'carto_map').value
        self.config_dir = p('configuration_directory', '').value
        self.config_base = p('configuration_basename', 'carto_localization.lua').value
        self.pos_std = p('reported_pos_std', 0.05).value      # [m] written into /amcl_pose
        self.yaw_std = p('reported_yaw_std_deg', 1.0).value
        # /initialpose this close to where Cartographer already is gets ignored: pure_pursuit's
        # drift fix sends small AMCL-style corrections, and each restart throws away the local
        # submaps (in the sim that made the error worse, not better)
        self.min_jump = p('min_restart_dist', 0.5).value
        self.min_turn = math.radians(p('min_restart_deg', 15.0).value)
        self.last = None           # (monotonic time, (x, y, yaw) in map) from /tracked_pose
        self.ignored = 0
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.amcl_pub = self.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', 10)
        self.create_subscription(PoseStamped, '/tracked_pose', self.on_tracked, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial, 10)
        self.create_service(Empty, '/request_nomotion_update', lambda req, res: res)
        self.states_cli = self.create_client(GetTrajectoryStates, '/get_trajectory_states')
        self.finish_cli = self.create_client(FinishTrajectory, '/finish_trajectory')
        self.start_cli = self.create_client(StartTrajectory, '/start_trajectory')
        self.busy = False
        self.pending = None        # newest /initialpose that arrived while a restart was running
        init = list(p('initial_pose', [0.0, 0.0, 0.0]).value)
        self.initial = tuple(init) if any(abs(v) > 1e-9 for v in init) else None
        if self.initial is not None:
            self.init_timer = self.create_timer(0.5, self.send_initial)
        self.get_logger().info(f'bridge up: {self.carto_frame} under {self.map_frame}')

    def map_from_carto(self):
        """Pose of carto_map in map, or None before the static transform arrives."""
        try:
            t = self.tf.lookup_transform(self.map_frame, self.carto_frame, Time()).transform
        except Exception:  # noqa: BLE001 - not there yet
            return None
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def on_tracked(self, msg):
        T = self.map_from_carto()
        if T is None:
            return
        q = msg.pose.orientation
        x, y, yaw = compose(T, (msg.pose.position.x, msg.pose.position.y, yaw_of(q)))
        self.last = (self.get_clock().now().nanoseconds * 1e-9, (x, y, yaw))
        out = PoseWithCovarianceStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, self.map_frame
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        c = out.pose.covariance
        c[0] = c[7] = self.pos_std ** 2
        c[35] = math.radians(self.yaw_std) ** 2
        self.amcl_pub.publish(out)

    # --- restart at a given pose -------------------------------------------------------------
    def send_initial(self):
        """The launch file's start pose, once TF and the Cartographer services are up."""
        if self.map_from_carto() is None or not self.start_cli.service_is_ready():
            return
        self.init_timer.cancel()
        self.get_logger().info('start pose from the launch arguments')
        self.go_to(self.initial)

    def on_initial(self, msg):
        q = msg.pose.pose.orientation
        if msg.header.frame_id and msg.header.frame_id != self.map_frame:
            self.get_logger().warn(f'/initialpose in "{msg.header.frame_id}", treating it as '
                                   f'"{self.map_frame}"')
        pm = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_of(q))
        if self.last is not None and self.get_clock().now().nanoseconds * 1e-9 - self.last[0] < 1.0:
            x, y, yaw = self.last[1]
            dturn = abs((pm[2] - yaw + math.pi) % (2 * math.pi) - math.pi)
            if math.hypot(pm[0] - x, pm[1] - y) < self.min_jump and dturn < self.min_turn:
                self.ignored += 1
                if self.ignored in (1, 10) or self.ignored % 100 == 0:
                    self.get_logger().info(
                        f'/initialpose within {self.min_jump} m / {math.degrees(self.min_turn):.0f} '
                        f'deg of the current pose: ignored ({self.ignored} so far)')
                return
        self.go_to(pm)

    def go_to(self, pm):
        """Restart localisation at pm = (x, y, yaw) in the map frame."""
        T = self.map_from_carto()
        if T is None:
            self.get_logger().warn('start pose ignored: no map -> carto_map transform yet')
            return
        pc = compose(inverse(T), pm)
        if self.busy:
            self.pending = pc
            return
        self.restart(pc)

    def restart(self, pc):
        if not (self.states_cli.service_is_ready() and self.finish_cli.service_is_ready()
                and self.start_cli.service_is_ready()):
            self.get_logger().warn('/initialpose ignored: Cartographer services not up yet')
            return
        self.busy = True
        self.get_logger().info(f'restarting at carto ({pc[0]:.2f}, {pc[1]:.2f}, '
                               f'{math.degrees(pc[2]):.0f} deg)')
        self.states_cli.call_async(GetTrajectoryStates.Request()).add_done_callback(
            lambda f: self.finish_active(f, pc))

    def finish_active(self, fut, pc):
        st = fut.result().trajectory_states
        active = [i for i, s in zip(st.trajectory_id, st.trajectory_state)
                  if s == TrajectoryStates.ACTIVE]
        self.finish_next(active, pc)

    def finish_next(self, active, pc):
        if not active:
            return self.start(pc)
        req = FinishTrajectory.Request()
        req.trajectory_id = int(active[0])
        self.finish_cli.call_async(req).add_done_callback(
            lambda f: self.finish_next(active[1:], pc))

    def start(self, pc):
        req = StartTrajectory.Request()
        req.configuration_directory = self.config_dir
        req.configuration_basename = self.config_base
        req.use_initial_pose = True
        req.relative_to_trajectory_id = 0          # the frozen map loaded from the .pbstream
        pose = Pose()
        pose.position.x, pose.position.y = pc[0], pc[1]
        pose.orientation.z, pose.orientation.w = math.sin(pc[2] / 2), math.cos(pc[2] / 2)
        req.initial_pose = pose
        self.start_cli.call_async(req).add_done_callback(self.started)

    def started(self, fut):
        r = fut.result()
        if r.status.code != 0:
            self.get_logger().error(f'start_trajectory failed: {r.status.message}')
        else:
            self.get_logger().info(f'localising as trajectory {r.trajectory_id}')
        self.busy = False
        if self.pending is not None:
            pc, self.pending = self.pending, None
            self.restart(pc)


def main():
    rclpy.init()
    node = CartoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
