#!/usr/bin/env python3
"""Straight-line speed-up / brake test: the car drives straight ahead from standstill, speeds up
to a target speed, holds it briefly, brakes and stops. Recorded (the control panel's 직선
가감속 테스트 records /scan /odom /sensors/...), `accel_test` then tells what the car really did.

    ros2 run waypoint_nav straight_test --ros-args -p target_speed:=3.0 -p brake_decel:=0.0

  target_speed   [m/s] speed to reach (lowered to what the free space ahead allows)
  brake_decel    [m/s^2] 0 = brake as hard as the car can (speed 0: the VESC brake current,
                 like a stop or the AEB), > 0 = slow the command down at this rate (like the
                 route plan's braking), to see where the wheels start to lock
  accel_rate     [m/s^2] 0 = ask for the target speed at once (the car's own limit), > 0 = ramp

Safety: it plans with a weak brake (safe_decel 2.5 m/s^2) and a margin (1 m) to whatever is
ahead within the car's width: the target speed is lowered until speed-up, hold and stop fit in
the free space, and it brakes early whenever the space ahead gets short. It also brakes for a
wall closer than 0.1 m beside the car, after max_dist metres, and when the scan or odometry
stops coming. The gamepad (RB held, joystick on) overrides it through the mux, and the panel's
E-STOP stops it. Drives /drive only: run it with the driver on and autonomous driving off.
"""
import math
import sys
import time

import numpy as np

CAR_FRONT = 0.42     # [m] front bumper ahead of base_link
CAR_REAR = 0.08      # [m] rear bumper behind base_link
HALF_WIDTH = 0.135   # [m]
LASER_X = 0.267      # [m] laser ahead of base_link
SCAN_MAX = 10.0      # [m] nothing seen = this far
MAX_TARGET = 6.0     # [m/s] refused above this
MAX_STEER = 0.10     # [rad] heading hold only, never a turn


def clearances(ranges, angle_min, inc, pad=0.15):
    """(ahead, side) from a scan: free distance ahead of the front bumper within the car's width
    plus `pad` either side, and the smallest gap beside the car body."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.05)
    x, y = r[ok] * np.cos(a[ok]) + LASER_X, r[ok] * np.sin(a[ok])
    front = (x > CAR_FRONT) & (np.abs(y) < HALF_WIDTH + pad)
    ahead = float(x[front].min() - CAR_FRONT) if front.any() else SCAN_MAX - CAR_FRONT
    beside = (x > -CAR_REAR - 0.1) & (x <= CAR_FRONT)
    side = float((np.abs(y[beside]) - HALF_WIDTH).min()) if beside.any() else math.inf
    return ahead, side


def stop_need(v, safe_decel, delay, margin):
    """[m] free space ahead needed to stop from v with a weak brake."""
    return v * delay + v * v / (2.0 * safe_decel) + margin


def fit_speed(ahead, target, hold, accel_guess, safe_decel, delay, margin):
    """Highest speed <= target whose speed-up (at accel_guess), hold and stop fit in `ahead`."""
    a = 1.0 / (2.0 * accel_guess) + 1.0 / (2.0 * safe_decel)
    b = hold + delay
    c = margin - ahead
    if c >= 0:
        return 0.0
    v = (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)
    return min(target, v)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class StraightRun:
    """The test without ROS: step() with the time and what the car sees gives the command."""

    def __init__(self, target, brake_decel=0.0, accel_rate=0.0, hold=0.3, countdown=2.0,
                 max_dist=8.0, accel_timeout=8.0, safe_decel=2.5, delay=0.15, margin=1.0,
                 side_min=0.10, steer_gain=1.0):
        self.target, self.brake_decel, self.accel_rate = target, brake_decel, accel_rate
        self.hold, self.countdown, self.max_dist = hold, countdown, max_dist
        self.accel_timeout, self.safe_decel, self.delay, self.margin = accel_timeout, safe_decel, delay, margin
        self.side_min, self.steer_gain = side_min, steer_gain
        self.phase = 'countdown'
        self.why = ''              # why the braking started
        self.full_brake = brake_decel <= 0
        self.cmd = 0.0
        self.t0 = self.t_last = self.yaw0 = None
        self.t_phase = None        # when the current phase began
        self.reached = None        # when the speed first reached the target
        self.still = None          # since when the car is standing, while braking
        self.brake_dist0 = None    # odometry distance when braking started
        self.peak = 0.0
        self.events = []           # (t, phase, note)

    def _enter(self, t, phase, note=''):
        self.phase, self.t_phase = phase, t
        self.events.append((t - self.t0, phase, note))

    def step(self, t, v, yaw, dist, ahead, side):
        """t [s], v [m/s] wheel speed, yaw [rad] odometry heading, dist [m] travelled,
        ahead / side [m] from clearances(). Returns (speed, steer)."""
        if self.t0 is None:
            self.t0 = self.t_last = self.t_phase = t
            self.yaw0 = yaw
            self.events.append((0.0, 'countdown', ''))
        dt, self.t_last = max(0.0, t - self.t_last), t
        self.peak = max(self.peak, v)
        if self.phase in ('done', 'abort'):
            return 0.0, 0.0
        if self.phase == 'countdown':
            if t - self.t0 >= self.countdown:
                self._enter(t, 'accel')
            else:
                return 0.0, 0.0
        steer = max(-MAX_STEER, min(MAX_STEER, -self.steer_gain * wrap(yaw - self.yaw0)))
        if self.phase == 'accel':
            if self.accel_rate > 0:
                self.cmd = min(self.target, self.cmd + self.accel_rate * dt)
            else:
                self.cmd = self.target
            if self.reached is None and v >= 0.95 * self.target:
                self.reached = t
            why = None
            if self.reached is not None and t - self.reached >= self.hold:
                why = f'목표 속도 {self.target:.2f} m/s 도달'
            elif ahead <= stop_need(max(v, 0.0), self.safe_decel, self.delay, self.margin):
                why = f'앞 공간 {ahead:.2f} m: 일찍 제동'
            elif side < self.side_min:
                why = f'옆 벽 {side:.2f} m: 제동'
            elif dist >= self.max_dist:
                why = f'{self.max_dist:.1f} m 주행: 제동'
            elif t - self.t_phase >= self.accel_timeout:
                why = f'{self.accel_timeout:.0f}초 안에 목표 속도 못 냄: 제동'
            if why is None:
                return self.cmd, steer
            self.why, self.brake_dist0 = why, dist
            self.cmd = min(self.cmd, max(v, 0.0))
            self._enter(t, 'brake', why)
        # brake
        if not self.full_brake:
            self.cmd = max(0.0, self.cmd - self.brake_decel * dt)
            # not slowing down enough for the space left (wheels locked, weak brake): full brake
            if ahead - 0.3 <= stop_need(max(v, 0.0), self.safe_decel, self.delay, 0.0):
                self.full_brake = True
                self.events.append((t - self.t0, 'brake', '앞 공간 부족: 최대 제동으로'))
        if self.full_brake:
            self.cmd = 0.0
        if abs(v) < 0.05:
            self.still = self.still if self.still is not None else t
            if t - self.still >= 0.5:
                self._enter(t, 'done')
                return 0.0, 0.0
        else:
            self.still = None
        return self.cmd, steer

    def abort(self, t, why):
        if self.phase not in ('done', 'abort'):
            self.why = why
            self._enter(t, 'abort', why)


def main(argv=None):
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    class StraightTest(Node):
        def __init__(self):
            super().__init__('straight_test')
            p = self.declare_parameter
            p('target_speed', 3.0)
            p('brake_decel', 0.0)
            p('accel_rate', 0.0)
            p('hold', 0.3)
            p('countdown', 2.0)
            p('max_dist', 8.0)
            p('margin', 1.0)
            p('safe_decel', 2.5)
            p('accel_guess', 2.5)     # [m/s^2] for the space plan only (low = more room kept)
            p('delay', 0.15)
            gp = lambda n: float(self.get_parameter(n).value)   # noqa: E731
            self.gp = gp
            self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
            self.phase_pub = self.create_publisher(String, '/straight_test/phase', 10)
            self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)
            self.scan = self.odom = None      # (time, ...) of the latest
            self.dist, self.last_odom_t = 0.0, None
            self.run = None
            self.started = time.monotonic()
            self.finish_until = None
            self.result = 1
            self.create_timer(0.02, self.tick)

        def on_scan(self, m):
            self.scan = (time.monotonic(), *clearances(m.ranges, m.angle_min, m.angle_increment))

        def on_odom(self, m):
            now = time.monotonic()
            v = m.twist.twist.linear.x
            if self.last_odom_t is not None:
                self.dist += v * (now - self.last_odom_t)
            self.last_odom_t = now
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.odom = (now, v, yaw)

        def send(self, speed, steer):
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.drive.speed, msg.drive.steering_angle = float(speed), float(steer)
            self.drive_pub.publish(msg)

        def say(self, text):
            self.get_logger().info(text)
            self.phase_pub.publish(String(data=text))

        def begin(self):
            gp = self.gp
            target = gp('target_speed')
            if not 0.5 <= target <= MAX_TARGET:
                self.say(f'목표 속도 {target:.2f}: 0.5 ~ {MAX_TARGET:.1f} m/s만 돼요')
                return False
            _, ahead, side = self.scan
            if abs(self.odom[1]) > 0.05:
                self.say('차가 서 있을 때만 시작해요')
                return False
            fit = fit_speed(ahead, target, gp('hold'), gp('accel_guess'), gp('safe_decel'),
                            gp('delay'), gp('margin'))
            self.say(f'앞 공간 {ahead:.2f} m (차 폭 안), 옆 {side:.2f} m')
            if fit < 1.0:
                self.say(f'앞 공간이 모자라요: 1 m/s도 못 내요. 더 긴 직선에서 하세요.')
                return False
            if fit < target - 0.01:
                self.say(f'앞 공간에 맞춰 목표 속도 {target:.2f} → {fit:.2f} m/s')
            if ahead > SCAN_MAX - 1.5:
                self.say('주의: 차 앞 10 m 안에 벽/박스가 안 보여요. 분석(accel_test)은 앞뒤 '
                         '방향을 잡아줄 물체가 있어야 정확해요.')
            bd = gp('brake_decel')
            self.say(f'목표 {fit:.2f} m/s, 제동 ' + ('최대 (속도 0 명령)' if bd <= 0 else f'{bd:.1f} m/s² 램프')
                     + f', {gp("countdown"):.0f}초 뒤 출발')
            self.run = StraightRun(fit, brake_decel=bd, accel_rate=gp('accel_rate'), hold=gp('hold'),
                                   countdown=gp('countdown'), max_dist=gp('max_dist'),
                                   safe_decel=gp('safe_decel'), delay=gp('delay'), margin=gp('margin'))
            self.dist = 0.0
            return True

        def tick(self):
            now = time.monotonic()
            if self.finish_until is not None:          # standing: hold the brake, then exit
                self.send(0.0, 0.0)
                if now >= self.finish_until:
                    raise SystemExit(self.result)
                return
            if self.scan is None or self.odom is None:
                if now - self.started > 5.0:
                    self.say('/scan 또는 /odom이 안 들어와요 (드라이버 켜졌나요?)')
                    self.finish_until = now
                return
            if self.run is None and not self.begin():
                self.finish_until = now + 0.5
                return
            r = self.run
            stale = now - self.scan[0] > 0.3 or now - self.odom[0] > 0.3
            if stale:
                r.abort(now, '스캔/오도메트리 끊김: 정지')
            n_events = len(r.events)
            speed, steer = r.step(now, self.odom[1], self.odom[2], self.dist, self.scan[1], self.scan[2])
            for t, phase, note in r.events[n_events:]:
                self.say(f'[{t:5.2f}s] {phase} {note}'.rstrip())
            self.send(speed, steer)
            if r.phase in ('done', 'abort'):
                brake = r.events[[e[1] for e in r.events].index('brake')][0] if any(
                    e[1] == 'brake' for e in r.events) else None
                self.say(f'끝: 최고 속도 {r.peak:.2f} m/s (바퀴), '
                         + (f'제동 거리 {self.dist - r.brake_dist0:.2f} m (바퀴), 제동 시작 {brake:.2f}s'
                            if r.brake_dist0 is not None else '제동 없음'))
                self.result = 0 if r.phase == 'done' else 1
                self.finish_until = now + 1.0

    rclpy.init(args=argv)
    node = StraightTest()
    code = 1
    try:
        rclpy.spin(node)
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else 1
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(5):              # never leave a speed command behind
                node.send(0.0, 0.0)
                time.sleep(0.02)
        except Exception:                   # noqa: BLE001 (context already shut down)
            pass
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
