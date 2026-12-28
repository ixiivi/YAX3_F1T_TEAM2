#!/usr/bin/env python3
"""Pure pursuit waypoint follower with obstacle bypass and localization recovery.

Pose comes from TF map -> base_link (AMCL), the path from a CSV (x,y,speed) made by
waypoint_editor. Publishes AckermannDriveStamped on /drive.

Starts PAUSED. Keys in this terminal:  enter: go   space: smooth stop   q: quit (hard stop)
Same from other programs: std_msgs/String 'go' / 'stop' / 'estop' on /pure_pursuit/command;
the status line is published on /pure_pursuit/status, notable events on /pure_pursuit/event.

With map_yaml set:
  * obstacle bypass: scan points that are not on the map are obstacles; the path is shifted
    sideways (never against the driving direction) just enough to pass them with clearance,
    and comes back to the line afterwards.
  * relocalization: when the scan stops fitting the map (localization lost) or the pose is far
    off the path, the car stops, finds its pose by scan matching, hands it to AMCL and drives
    on. It never backs up for this.
  * hit recovery (reverse_enabled): when the LiDAR sees a map wall right in front of the bumper,
    or at the front wheels while the car cannot get on (a wall alongside alone is no hit), it brakes, backs up along the track it just drove (that space was free a
    moment ago; the rear is a LiDAR blind spot) while turning parallel to the nearby wall, and
    drives on. Each attempt without progress backs up further; after max_attempts it waits
    until the way is free. With reverse_enabled off there is no hit detection at all.
It also stops by itself when the pose is stale, something is on the arc it is about to drive
(AEB), no bypass is free, or the end of an open path is reached.

Every run is recorded as a CSV in run_log_dir (see run_log.py).
"""
import csv
import math
import os
import select
import sys
import termios
import threading
from collections import deque
import time
import tty

import numpy as np
import rclpy
import rclpy.duration
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

try:  # the VESC state is logged only; the planner runs without the driver package too
    from vesc_msgs.msg import VescStateStamped
except ImportError:  # pragma: no cover
    VescStateStamped = None

from waypoint_nav.global_localize import initial_pose_msg
from waypoint_nav.car_limits import car_limits_file, load_car_limits
from waypoint_nav.path_tools import BOOST, BRAKE
from waypoint_nav.run_log import RunLog
from waypoint_nav.scan_match import MapMatcher, scan_rays

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _num(value):
    return '' if value is None else f'{value:.3f}'


def load_waypoints(path):
    with open(os.path.expanduser(path)) as f:
        rows = [r for r in csv.DictReader(f)]
    xy = np.array([[float(r['x']), float(r['y'])] for r in rows])
    v = np.array([float(r.get('speed') or 1.0) for r in rows])
    return xy, v


def replan_speeds(path, accel, stop_decel, boost_accel, brake_decel, grip):
    """(speeds, zones, note) of a saved route planned again with these car limits: the route's
    top speed, lowest speed and lateral accel from <route>.edit.json, speed-up / slow-down
    PLAN_SHARE of accel / stop_decel, the full-throttle / full-brake marks of the CSV. None
    with the reason when the route has no saved plan (saved before 2026-12-18, or the CSV was
    changed by hand after saving): then it drives the CSV speeds as they are."""
    from waypoint_nav import route_plan
    from waypoint_nav.path_tools import plan_rates, race_profile, read_csv, read_marks
    plan, closed = route_plan.saved_route(os.path.expanduser(path))
    if not all(k in plan for k in ('vmax', 'vmin', 'alat')) or closed is None:
        return None, None, '경로 계획값이 없어서 (.edit.json 없음 또는 CSV가 저장 뒤 바뀜) CSV 속도 그대로'
    xy = read_csv(os.path.expanduser(path))
    # the editor's own path from its points: the CSV keeps 0.1 mm, which shakes the curvature
    # (and so corner speeds by up to 0.17 m/s); used when it is the CSV's path within 1 mm
    from waypoint_nav.path_tools import build_path
    kept = route_plan.saved_edit(os.path.expanduser(path))
    try:
        exact = build_path(kept['points'], closed, set(kept.get('straight', [])))[0]
        if exact.shape == xy.shape and np.abs(exact - xy).max() < 1e-3:
            xy = exact
    except (KeyError, ValueError, TypeError, IndexError):
        pass
    alon, abrake = plan_rates(accel, stop_decel)
    v, zone = race_profile(xy, closed, plan['vmax'], plan['vmin'], plan['alat'], alon, abrake,
                           read_marks(os.path.expanduser(path)), boost_accel, brake_decel,
                           stop_decel, grip)
    note = (f'speed-up {alon:.2f}, slow-down {abrake:.2f} (0.9 x car), lateral {plan["alat"]:.2f}, '
            f'grip {grip:g}' + (' (off)' if grip <= 0 else ''))
    return v, zone, note


def load_zones(path):
    """The editor's zone column: 'boost' / 'brake' where the car drives flat out, else ''."""
    with open(os.path.expanduser(path)) as f:
        return np.array([(r.get('zone') or '').strip() for r in csv.DictReader(f)], dtype=object)


class PurePursuit(Node):
    def replan_route(self, wp_file):
        gp = self.gp
        v, zone, note = replan_speeds(wp_file, gp('accel'), gp('stop_decel'), gp('boost_accel'),
                                      gp('brake_decel'), gp('grip'))
        if v is None or len(v) != len(self.v_ref):
            self.get_logger().warn(f'route speeds not re-planned: {note}')
            return
        ds = np.linalg.norm(np.diff(self.xy, axis=0, append=self.xy[:1]), axis=1)[:len(v) - (not self.closed)]

        def lap(s):
            s = np.asarray(s, float)
            mid = (s + np.roll(s, -1)) / 2 if self.closed else (s[:-1] + s[1:]) / 2
            return float(np.sum(ds / np.maximum(mid, 1e-3)))
        self.get_logger().info(
            f'route speeds re-planned with the car limits: {note}; '
            f'{self.v_ref.min():.2f}..{self.v_ref.max():.2f} -> {v.min():.2f}..{v.max():.2f} m/s, '
            f'planned lap {lap(self.v_ref):.2f} -> {lap(v):.2f} s')
        self.v_ref, self.zone = np.asarray(v, float), np.asarray(zone, dtype=object)

    def __init__(self):
        super().__init__('pure_pursuit')
        p = self.declare_parameter
        # 차 한계 defaults from car_limits.yaml, so every panel and a plain ros2 run drive alike;
        # a -p on the command line still wins
        car = load_car_limits()
        p('waypoint_file', '')
        p('map_yaml', '')            # enables obstacle bypass and localization recovery
        p('max_speed', 1.0)          # hard cap on top of the CSV speeds [m/s]
        p('speed_scale', 1.0)        # multiplies CSV speeds
        p('min_speed', 0.5)          # below this the sensorless motor cogs (driving straight)
        p('min_speed_per_rad', 1.0)  # added per rad of steering: turning loads the motor more
        p('lookahead_min', 0.6)      # [m]
        p('lookahead_gain', 0.4)     # lookahead = min + gain * speed
        p('wheelbase', 0.33)
        p('max_steer', 0.34)
        # AEB: stop if a scan point lies on the arc the car is about to drive (current steering),
        # within the stopping distance (aeb_base + v * aeb_delay + v^2 / 2 aeb_decel) ahead of the
        # bumper and aeb_half_width of the arc. Tight on purpose (2026-11-09): 1 cm at standstill
        # and beside the body, so the car is not frozen by a wall it would not touch
        # car body around base_link (rear axle centre), measured 2026-11-03
        p('car_front', 0.42)         # [m] front bumper ahead of base_link (wheelbase 0.33 + 0.09)
        p('car_rear', 0.08)          # [m] rear bumper behind base_link
        p('car_half_width', 0.135)   # [m] (width 0.27 over the wheels, measured 2026-11-09)
        p('aeb_base', 0.01)          # [m] gap kept ahead of the front bumper at standstill
        p('aeb_delay', 0.15)         # [s] scan + command latency before the brake acts
        p('aeb_decel', 3.0)          # [m/s^2] braking assumed for the stopping distance
        p('aeb_half_width', 0.145)   # [m] half car width 0.135 + 1 cm
        # AEB slow-down: when braking at this rate still stops in front of the obstacle, ramp the
        # speed down by motor speed control instead of the full brake current. Speed 0 at 4 m/s
        # locked the wheels (wheel speed fell 10-19 m/s^2, car slid off the line, 2026-12-22);
        # the car itself stops at about 3-4 m/s^2. 0 = always the full brake (old behaviour)
        p('aeb_brake_decel', 4.0)    # [m/s^2]
        p('laser_x', 0.267)          # laser position ahead of base_link [m] (6.3 cm behind front axle)
        p('pose_timeout', 0.5)       # [s] odometry older than this = no pose
        # the map pose is AMCL's last correction (map->odom) on top of the newest odometry, so a
        # late AMCL no longer freezes the pose: at 3-4 m/s AMCL fell 0.5 s behind, the old TF
        # lookup said NO POSE and the car braked hard (2026-11-15). Only when AMCL has sent
        # nothing for pose_hold_max is the pose gone
        p('pose_hold_max', 1.5)      # [s]
        # a new AMCL correction is eased in over this time instead of jumping (0 = at once);
        # corrections larger than pose_blend_max_jump (a relocalization) are taken at once
        p('pose_blend_time', 0.2)    # [s]
        p('pose_blend_max_jump', 1.0)  # [m]
        p('accel', car['accel'])     # [m/s^2] speed-up limit; the VESC speed ramp allows ~6 (2026-11-15)
        # [m/s^2] motor-controlled slow-down for space / slower corners (3.3, measured 2026-11-14).
        # The editor plans with the same car_limits.yaml value: change it there, not with -p
        p('stop_decel', car['stop_decel'])
        # full-throttle / full-brake zones from the waypoint editor's marks (zone column). The
        # editor plans with the same car_limits.yaml values: change them there, not with -p
        p('boost_accel', car['boost_accel'])  # [m/s^2] speed-up in a full-throttle zone, steering centred
        p('brake_decel', car['brake_decel'])  # [m/s^2] slow-down in a full-brake zone
        p('grip', car['grip'])       # [m/s^2] floor grip for the route re-plan (friction circle), 0 = off
        # plan the route's speeds again at start with the car limits above (speed-up / slow-down
        # = PLAN_SHARE of accel / stop_decel, the friction circle at grip), keeping its own top
        # speed, lowest speed and lateral accel from <route>.edit.json. false = the CSV as saved
        p('replan', True)
        # in a full-throttle zone this replaces steer_alat (corner exits speed up early); 0 = off
        p('boost_steer_alat', car['boost_steer_alat'])   # [m/s^2] (rubber floor, 2026-11-15)
        # target the CSV speed this far ahead [s of driving]: speeds up before the faster part
        # and honours any slower point within it early. Off by default: in a lap simulation
        # (2026-11-09) 0.3 s made every corner apex 0.3-0.4 m/s too fast for the CSV's lateral
        # limit. Corner exits already speed up from the apex at accel. Use it only if the real
        # car visibly lags the CSV speeds. 0 = off
        p('speed_preview', 0.0)
        p('rate', 40.0)
        p('autostart', False)        # start driving without pressing enter (simulation tests)
        # obstacle bypass
        p('avoid_enabled', True)
        p('avoid_max_offset', 0.6)   # [m] furthest sideways shift from the line
        p('avoid_clearance', 0.185)  # [m] path to obstacle / wall: half width 0.135 + 5 cm (tracking error)
        p('avoid_slope', 0.5)        # sideways metres per metre driven while shifting, at most
        p('avoid_horizon', 3.0)      # [m] how far ahead a shifted path must be free, at least
        # race, do not crawl (2026-11-09): look further ahead the faster the car goes, shift at a
        # steady sideways speed (so earlier and longer at speed), take the side with more room,
        # and keep the raceline speed while shifted. 0 restores the fixed values above.
        p('avoid_time', 1.5)         # [s] horizon = speed x this, from avoid_horizon ...
        p('avoid_horizon_max', 5.0)  # [m] ... up to this (the scan is used out to 5 m)
        p('avoid_lat_speed', 0.8)    # [m/s] sideways speed while shifting
        p('avoid_room_weight', 2.0)  # prefer the shift with more room to obstacles and walls ...
        p('avoid_room_cap', 0.6)     # [m] ... up to this much room
        p('avoid_speed', 0.0)        # [m/s] speed cap while shifted; 0 = keep the raceline speed
        # scan points further than this from any map wall are obstacles; generous, because a few
        # cm of AMCL error already moves wall points off the mapped walls
        # what counts as an obstacle. 'track': clusters of scan points that the map does not explain,
        # lie inside the track measured across the route (ForzaETH race_stack style) and are small
        # enough to be an object. With the pose a little off, walls fall outside the track or are
        # too long; mapped furniture inside a room-sized "track" stays explained by the map.
        # 'map': only the first test, points far from the mapped walls (the earlier rule).
        p('obstacle_filter', 'track')
        p('track_inflation', 0.10)   # [m] keep this far inside the track walls
        p('track_width_max', 2.0)    # [m] cap on the measured half width of the track
        p('obs_cluster_gap', 0.15)   # [m] neighbouring scan points further apart split a cluster
        p('obs_min_points', 6)       # fewer points is noise (ForzaETH uses 10; 6 keeps far cones)
        p('obs_max_size', 0.5)       # [m] longer clusters are walls, not objects
        p('obstacle_min_map_dist', 0.25)
        # no free way around (ForzaETH state machine style): trail the obstacle instead of
        # stopping, and when stuck behind it for a while, escape towards the widest gap
        # AEB holding the car in front of a map wall (e.g. pushed into a corner): back off a
        # little, steering so the nose turns towards the route, and drive on. Needs reverse_enabled.
        p('aeb_backoff_after', 0.75) # [s] AEB stop this long first (halved 2026-11-09)
        p('aeb_backoff_dist', 0.10)  # [m] each back-off, at least ...
        p('aeb_backoff_max_dist', 0.50)  # [m] ... and on until a forward way is free, at most
        p('aeb_escape', True)        # AEB blocked: creep on with the closest free steering instead
        p('escape_keep_speed', False) # good pose: keep the current speed on a free escape arc (sim 2026-11-15:
                                      # it reached the obstacle faster, then braked harder; off until tried)
        p('aeb_escape_speed', 1.2)   # [m/s] escape / follow-the-gap speed while the pose is good ...
        p('aeb_escape_fit', 0.7)     # ... (map fit at least this); otherwise min_speed
        p('aeb_escape_dist', 0.50)   # [m] ... whose path is free at least this far past the bumper
        p('aeb_clear_time', 0.5)     # [s] AEB free this long before the hold timer starts over
        p('aeb_backoff_max', 6)      # back-offs in a row before only waiting
        p('trail_gap', 0.5)          # [m] bumper to obstacle distance kept while trailing
        p('trail_gain', 1.0)         # [1/s] speed per metre of gap beyond trail_gap
        p('trail_lane', 0.36)        # [m] obstacles this close to the followed line are in the way
        p('ftg_after', 1.5)          # [s] stopped behind an obstacle this long: follow the gap (halved 2026-11-09)
        p('ftg_time', 2.0)           # [s] length of one follow-the-gap escape
        p('ftg_fov_deg', 70.0)       # [deg] half angle searched for the gap
        p('ftg_min_range', 1.0)      # [m] beams shorter than this are no gap
        # pose skew self-correction (legacy race_stack): when the pose is off, every wall return
        # lands off the mapped walls and turns into an obstacle. The median distance of the scan
        # points to the walls measures that offset on every scan; the threshold is raised by it.
        # 2026-11-08 at 3 m/s: map fit < 0.6 gave a median of 88-152 "obstacles" and 31% BLOCKED,
        # fit > 0.8 gave none. Real obstacles are few points, so they barely move the median.
        p('skew_gain', 1.0)          # 0 = off
        p('skew_max', 0.35)          # [m] cap on the added threshold
        # localization recovery
        p('recovery_enabled', True)
        # below this fit while driving, search near the pose and hand the better one to AMCL
        # without stopping (AMCL drifts while moving; standing still it fits ~98%)
        # drift fix: a local scan-match search corrects AMCL on the fly while driving. Off = AMCL
        # alone (relocalization when lost still works). In the venue log (2026-11-14, 120 fixes)
        # AMCL kept 80 of 99 corrections and the fit never got worse, so it stays on by default
        p('drift_fix_enabled', True)
        p('track_fit', 0.7)
        # a correction this large is refused while the fit is already ok_fit or more: on the
        # left1043 spiral a 99 cm fix at fit 72% put the car into the next lane (qualifying 2,
        # 2026-11-15). Large fixes from a really low fit (3-27%) still go through
        p('track_max_jump', 0.40)    # [m]
        p('track_ok_fit', 0.65)      # 0.5 blocked real 40-90 cm fixes at fit 50-56% (normal on
                                     # left1043 is 0.6-0.65), the drift grew until the pose was lost
        p('track_radius', 0.5)       # [m] search window around the pose at scan time
        p('track_yaw_deg', 15.0)     # [deg]
        # a person or an obstacle in front of the LiDAR drops the fit for a moment while the pose
        # is still right (in the logs most stops found the pose within 5 cm): judge over 1 s
        p('lost_fit', 0.30)          # scan fraction on map walls below this ...
        p('lost_time', 1.0)          # ... for this long [s] = localization lost
        # bypassing shifts the car up to avoid_max_offset off the line, plus pose error in corners
        p('off_path_limit', 1.5)     # [m] further than this from the path = localization lost ...
        p('return_fit', 0.5)         # ... unless the map fit is at least this: then the pose is
                                     # right, the car really left the course: drive back to it
        p('return_speed', 1.0)       # [m/s] speed while driving back to the course
        # at speed the fit drops while the pose is right (2026-11-10 log: 0.14-0.19 at 3-4 m/s,
        # stopped twice for nothing): faster than this and near the path, low fit is not lost
        p('lost_speed', 2.0)         # [m/s] (commanded or measured) ...
        p('lost_yaw_rate', 40.0)     # [deg/s] ... or turning/drifting faster than this (IMU):
                                     # in a drift the fit fell to 2% with the pose right (2026-11-11)
        # the search lands where the car already was but the fit stays low: the pose was right,
        # the surroundings differ from the map there. Drive on and ignore low fit for a while
        p('same_pose_dist', 0.3)     # [m] ...
        p('same_pose_yaw_deg', 15.0) # [deg]
        p('changed_area_dist', 3.0)  # [m] driven before low fit counts again
        # the speed the car can turn at with the steering it is about to use: at full lock and
        # 2.95 m/s it slid 1.5 m off the course (2026-11-10). v <= sqrt(steer_alat * radius)
        # 8 on the rubber floor (2026-11-15): corners peaked at about 8 m/s^2 without sliding
        p('steer_alat', car['steer_alat'])   # [m/s^2] 0 = off
        p('resume_fit', 0.6)         # needed after relocalizing to drive on
        p('accept_fit', 0.75)        # a local re-search result is trusted from this fit on
        # a car or a box in the lane is not on the map, but a pose shifted sideways can lay its
        # points on the next wall: on the outer straight the drift fix moved the car onto the
        # inner lane whenever one was ahead (2026-11-14). Scan points this close to a detected
        # obstacle are left out of the map fit and the pose searches. 0 = off
        p('scan_deskew', True)       # undo the car's own motion during one scan (18.75 ms: 9 cm at 5 m/s)
        # [s] first beam relative to the scan stamp: urg stamps on receipt; turning the car by hand
        # against the IMU put mid-sweep 2 ms before the stamp (2026-11-14), sweep 18.75 ms
        p('scan_first_beam', -0.0114)
        p('match_obstacle_margin', 0.20)  # [m]
        # where the lanes run side by side, a pose drifted onto the next lane fits about as well
        # (venue 2026-11-14: lost at waypoint 263 after a corner, put back on the inner lane at
        # 477). Search around the route point the car was following too, and take that pose
        # unless the other one fits this much better; then pick the waypoint near there
        p('route_prior_dist', 1.0)   # [m] search radius around that route point, 0 = off
        p('route_prior_margin', 0.05)
        p('global_heading_tol_deg', 45.0)  # global search tries headings this close to the
                                           # route first [deg], 0 = all headings at once
        # relocalizing never moves the car further from where it last surely was than it can have
        # driven since: stopped at a wall it jumped 9-13 m to a wrong place at fit 91-100%
        # (2026-11-14). Out of reach twice in a row: the whole map after all (a real big error)
        p('jump_trust_fit', 0.85)    # a pose with this fit while driving is trusted
        # the IMU heading survives anything (wheel spin, a hand turn): the heading at the last
        # trusted pose plus the odom (gyro) turn since. Searches try only headings this close to
        # it instead of the route direction: with the car turned round by hand the route-
        # direction search could only find a look-alike place facing forward and the car drove
        # the lap backwards (2026-11-15). 0 = route direction as before
        p('imu_heading_tol_deg', 35.0)
        # first try only this close to where odometry puts the car (trusted pose + odom since):
        # less than half a lane, so the neighbouring lane of a spiral cannot win on fit alone.
        # Good enough there (accept_fit): taken. Otherwise the wider searches as before. 0 = off
        p('odom_first_radius', 0.6)  # [m]
        p('jump_base', 1.0)          # [m] reach around the trusted pose moved on by odom ...
        p('jump_gain', 0.5)          # ... plus this per m driven since, 0 base = off
        p('jump_free_after', 3)      # searches within reach before the whole map is allowed (1 -> 3,
                                     # 2026-11-15: on the left1043 spiral the whole map found look-alike corridors 4-10 m, 90 deg off)
        # while it relocalizes the car keeps rolling into the widest free gap ahead at this speed
        # (AEB still guards the arc): standing 2-24 s per search cost whole laps (2026-11-14).
        # The pose found for the search scan is moved on by the odom since. 0 = stand still
        p('search_drive_speed', 0.0)  # [m/s] 0 = stand still (default since 2026-11-15: rolling grew the reach)
        # the last metres of scans, chained by odom, join the relocalization search: one scan at a
        # wall sees one wall that fits anywhere, the corner behind the car fits one place only
        # 10 m (was 5): inner and outer lanes of the left1043 spiral differ in radius, and a longer
        # curved stretch fits only one of them (relocalizations jumped 1.2-1.6 m to the next lane)
        p('trail_len', 10.0)         # [m] driven distance of scans kept, 0 = off
        p('trail_step', 0.4)         # [m] one scan kept per this much driving
        p('trail_points', 150)       # at most this many trail points join a search (search time)
        # driving against the route (a relocalization put the car the wrong way round, or the car
        # really turned): stop and relocalize at once instead of following a route behind it
        p('wrong_way_deg', 120.0)    # [deg] heading off the route direction by more ..., 0 = off
        p('wrong_way_time', 0.5)     # [s] ... for this long while driving forward
        p('global_min_gain', 0.10)   # a far-away global result must fit this much better than the
                                     # nearby one: along a straight many far spots fit about as well
        p('reverse_enabled', True)
        p('reverse_dist', 0.4)       # [m] back along the driven track, times the attempt number
        p('reverse_speed', 1.0)      # [m/s]
        p('reverse_timeout', 3.0)    # [s]
        p('reverse_settle', 0.1)     # [s] brake at least this long before reversing
        p('reverse_settle_max', 1.0) # [s] reverse after this even if odom still reports motion
        p('search_settle', 0.1)      # [s] the pose search uses a scan at least this much newer
        p('verify_time', 0.3)        # [s] AMCL gets this long with the new pose before the check
        # ... and up to this long while its pose is not yet where it was put. With update_min_d
        # 0.20 a standing car got no AMCL update after /initialpose: the check read the old pose,
        # failed with 5%, and the same good pose was found and rejected again and again
        # (2026-11-15). So AMCL is also asked for an update without motion while it waits
        p('verify_max', 1.5)         # [s]
        p('align_gain', 0.6)         # steering per rad of angle to the side wall while reversing
        p('max_attempts', 3)         # recoveries in a row without progress before no more reverse
        p('progress_dist', 1.0)      # [m] driven past the trouble spot for it to count as progress
        p('retry_wait', 2.5)         # [s] blocked this long after max_attempts: back up again
        # hit detection, LiDAR only: wheels can spin freely against a wall, so odometry cannot tell
        p('contact_band', 0.03)      # [m] points this close to the body count as contact ...
        p('contact_front_x', 0.25)   # ... only from here forward [m]: front wheels (axle 0.33,
                                     # minus a wheel radius) and the bumper
        p('contact_points', 3)       # ... at least this many, on two scans in a row ...
        p('contact_wall_dist', 0.25) # ... and this close to a map wall (a car is not a wall)
        # In front of the bumper that is a hit at once. Beside the front wheels it only is when the
        # car cannot get on: driving close along a wall put points there too and backed the car
        # up for nothing (2026-11-08). Stuck = forward command, odom moved less than this:
        p('stall_time', 0.3)         # [s]
        p('stall_dist', 0.02)        # [m]
        # logged only (scan_change, frozen_s): shows a car stuck without a visible contact
        p('frozen_change', 0.08)     # [m] a beam changed if its range moved more than this
        p('frozen_fraction', 0.04)   # below this fraction of changed beams the scan is frozen
        p('run_log_dir', '~/MAGP/MAGP/runs')  # CSV record of each run; empty = off
        p('run_log_rate', 10.0)      # [Hz]
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.gp = gp

        wp_file = gp('waypoint_file')
        if not wp_file:
            raise SystemExit('waypoint_file parameter is required')
        self.xy, self.v_ref = load_waypoints(wp_file)
        self.zone = load_zones(wp_file)
        self.closed = np.linalg.norm(self.xy[0] - self.xy[-1]) < 0.5
        if gp('replan'):
            self.replan_route(wp_file)
        csv_max = float(self.v_ref.max() * gp('speed_scale'))
        if gp('max_speed') > csv_max + 1e-6:
            self.get_logger().warn(
                f'max_speed {gp("max_speed"):.2f} is above the CSV speeds (max {csv_max:.2f}); '
                'the CSV wins. Regenerate the waypoints with a higher vmax or raise speed_scale.')
        self.v_ref = np.minimum(self.v_ref * gp('speed_scale'), gp('max_speed'))
        if (self.zone != '').any():
            self.get_logger().info(
                f'full throttle {int((self.zone == BOOST).sum())} / full brake '
                f'{int((self.zone == BRAKE).sum())} waypoints (max_speed still caps them)')
        self.get_logger().info(
            f'{len(self.xy)} waypoints from {wp_file}, '
            f'{"closed loop" if self.closed else "open path"}, '
            f'speed {self.v_ref.min():.2f}..{self.v_ref.max():.2f} m/s')
        # left normals and segment lengths of the path, for sideways shifts
        nxt = np.roll(self.xy, -1, 0) if self.closed else np.vstack([self.xy[1:], self.xy[-1:]])
        prv = np.roll(self.xy, 1, 0) if self.closed else np.vstack([self.xy[:1], self.xy[:-1]])
        t = nxt - prv
        t /= np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
        self.normal = np.column_stack([-t[:, 1], t[:, 0]])
        self.seg = np.linalg.norm(np.roll(self.xy, -1, 0) - self.xy, axis=1)

        self.min_speed = gp('min_speed')
        self.min_speed_per_rad = gp('min_speed_per_rad')
        self.ld_min, self.ld_gain = gp('lookahead_min'), gp('lookahead_gain')
        self.wheelbase, self.max_steer = gp('wheelbase'), gp('max_steer')
        self.aeb_base, self.aeb_delay, self.aeb_decel = gp('aeb_base'), gp('aeb_delay'), gp('aeb_decel')
        self.aeb_half_width, self.laser_x = gp('aeb_half_width'), gp('laser_x')
        self.car_front, self.car_rear = gp('car_front'), gp('car_rear')
        self.car_half_width = gp('car_half_width')
        self.pose_timeout = gp('pose_timeout')
        self.accel, self.stop_decel = gp('accel'), gp('stop_decel')
        self.get_logger().info(
            'car limits [m/s^2] (' + car_limits_file() + ', a -p wins): ' + ', '.join(
                f'{n} {gp(n):.2f}' for n in ('accel', 'stop_decel', 'steer_alat', 'boost_steer_alat',
                                             'boost_accel', 'brake_decel')))
        # the panel changes accel / stop_decel while driving (ros2 param set): keep them in step
        from rclpy.parameter import Parameter
        from rcl_interfaces.msg import SetParametersResult

        def on_params(params):
            for prm in params:
                if prm.name in ('accel', 'stop_decel') and prm.type_ in (Parameter.Type.DOUBLE,
                                                                       Parameter.Type.INTEGER):
                    setattr(self, prm.name, float(prm.value))
            return SetParametersResult(successful=True)
        self.add_on_set_parameters_callback(on_params)
        self.dt = 1.0 / gp('rate')

        self.matcher = None
        # 'cuda': the pose searches score candidates on the Jetson GPU (same answers, ~3-4x faster
        # whole-map search on the venue maps, 2026-11-15). 'cpu' = as before. Read at start only
        p('match_device', 'cpu')
        if gp('map_yaml'):
            self.matcher = MapMatcher(gp('map_yaml'), self.laser_x, device=gp('match_device'))
            self.get_logger().info(f'pose search on {self.matcher.device_note}')
            self.d_left, self.d_right = self.track_widths()
            self.route_tree = cKDTree(self.xy)
            self.get_logger().info(
                f'track half widths along the route: left {self.d_left.min():.2f}..'
                f'{self.d_left.max():.2f} m, right {self.d_right.min():.2f}..{self.d_right.max():.2f} m')
            inside = float(self.matcher.inside(self.xy[:, 0], self.xy[:, 1]).mean())
            if inside < 0.9:
                raise SystemExit(f'웨이포인트의 {(1 - inside) * 100:.0f}%가 맵 밖에 있어요. '
                                 f'{wp_file} 은(는) {gp("map_yaml")} 맵용이 아닌 것 같아요.')
        else:
            self.get_logger().warn('no map_yaml: obstacle bypass and recovery are off')
        self.avoid_on = bool(self.matcher)    # and avoid_enabled, read each cycle
        self.recovery_on = bool(self.matcher) and gp('recovery_enabled')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.path_pub = self.create_publisher(Path, '/waypoints', LATCHED)
        self.target_pub = self.create_publisher(Marker, '/pure_pursuit/target', 10)
        self.avoid_pub = self.create_publisher(Path, '/pure_pursuit/avoid_path', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        # AMCL updates only after update_min_d / update_min_a of motion; this asks it for one now
        self.nomotion_cli = self.create_client(Empty, '/request_nomotion_update')
        self.nudged_at = 0.0
        self.reloc_put = None             # (map pose put into AMCL, odom then) for the check
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        # for the run log only: measured speed and accelerations, to compare with the plan
        self.odom_v = self.imu = None
        self.odom_w = 0.0
        self.odom_path, self.odom_last = 0.0, None   # [m] distance driven (odom), last odom xy
        self.trust, self.far_cuts = None, 0           # (map pose, odom pose, odom_path) / count
        self.search_yaw = None                        # IMU-predicted heading for the search
        self.scan_trail = deque()                          # (odom_path, Nx2 odom-frame points)
        self.wrong_since, self.wrong_hold = None, 0.0  # odom_path until which it is not judged
        self.search_guess = self.quiet_from = None
        self.search_odom = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/sensors/imu/raw', self.on_imu, qos_profile_sensor_data)
        # also for the log: where position jumps come from (AMCL, our drift fixes, TF age,
        # CPU) and what the motor does (wheel spin at the start, braking)
        self.amcl = None            # (receive time, xy std, yaw std)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        self.vesc = None            # (wheel speed m/s from erpm, motor A, duty, battery V)
        p('erpm_gain', 4353.0)      # speed_to_erpm_gain in vesc.yaml, for the logged wheel speed
        if VescStateStamped is not None:
            self.create_subscription(VescStateStamped, '/sensors/core', self.on_vesc, 10)
        self.pose_age = self.scan_age = self.loop_ms = None
        self.mo_stamp, self.mo_seen = None, time.monotonic()   # last AMCL map->odom and when
        self.mo_used, self.mo_used_t = None, 0.0               # the eased-in map->odom in use
        self.no_pose_why = ''
        self.last_fix = None        # (cm, deg) of the last drift fix, logged once
        self.v_limit = ''
        # remote control (control panel): 'go', 'stop' (smooth), 'estop' (brake now)
        self.create_subscription(String, '/pure_pursuit/command', self.on_command, 10)
        self.status_pub = self.create_publisher(String, '/pure_pursuit/status', 10)
        self.event_pub = self.create_publisher(String, '/pure_pursuit/event', 10)

        self.scan = None
        self.scan_xy = np.empty((0, 2))   # scan points in the base_link frame
        self.idx = None
        self.lost_idx = None              # waypoint followed when localization was lost
        self.running = gp('autostart')
        self.speed_cmd = 0.0
        self.status = 'paused'
        self.offset = 0.0                 # current sideways shift of the followed line [m]
        self.last_line, self.blocked_since = None, 0.0
        self.fit = None
        self.low_since = None
        self.last_fit_t = 0.0
        self.mode = 'drive'               # drive | reverse | search | verify | wait
        self.attempts = 0
        self.trail = []                   # recent forward track in the odom frame
        self.search_result = None
        self.searching = False
        self.search_wait = None
        self.tracking = False             # a nearby search for drift correction is running
        self.track_result = None
        self.track_gen = 0
        self.corrections = 0
        self.contact_xy = np.empty((0, 2))  # scan points right at the body, base_link frame
        self.contact_scans = 0            # scans in a row with contact
        self.contact_front = np.empty((0, 2))  # the part of it in front of the bumper
        self.front_scans = 0
        self.stall_ref = None             # (odom x, y, time) while checking for a stuck car
        self.frozen_ref, self.frozen_since = None, time.monotonic()
        self.scan_change = 0.0            # fraction of beams changed since frozen_ref
        self.skip_search = False          # this recovery only backs up: the pose was fine
        self.rev_blind = False            # backing up without a driven track to retrace
        self.aeb_hit_pts = np.empty((0, 2))  # scan points the last AEB check stopped for
        self.aeb_since = None             # AEB holding the car since
        self.aeb_last = 0.0               # last cycle AEB stopped the car
        self.backoffs = 0                 # AEB back-offs in a row
        self.backoff_at = None            # odom position of the last back-off
        self.rev_dist_override = None     # set by an AEB back-off: its distance ...
        self.rev_want_steer = 0.0         # ... and the forward steering it backs off for
        self.rev_steer_override = None    # ... and its fixed steering
        self.wait_since = None            # blocked with no reverse attempts left, since when
        self.wait_t0 = 0.0
        self.verify_at = 0.0
        self.recovered_at = None          # odom position where the last recovery drove off
        self.trouble_at = None            # odom position where the last recovery started
        self.rev_start, self.rev_t0, self.rev_last = None, 0.0, None
        self.cmd = (0.0, 0.0)             # last speed and steering sent
        self.v_want = 0.0
        self.plan = {}                    # last choose_offset result, for the run log
        self.skew = 0.0                   # pose skew added to the obstacle threshold [m]
        self.n_clusters = 0               # objects found by the track obstacle filter
        self.last_obs = None              # obstacle points of the last plan, for trailing
        self.cur_slope = 0.5              # sideways shift per metre in use (set by choose_offset)
        self.trail_stop_since = None      # stopped behind an obstacle since
        self.ftg_until = 0.0              # follow-the-gap escape running until
        self.pose_seen = None
        self.err_seen = None
        self.events = []
        self.run_log = RunLog(gp('run_log_dir'), self.get_logger().warn)
        self.publish_path()
        self.create_timer(1.0 / gp('rate'), self.timed_step)
        self.create_timer(0.2, lambda: self.status_pub.publish(String(data=self.status)))
        self.create_timer(1.0 / gp('run_log_rate'), self.log_row)

    # ---------- commands / io ----------
    def go(self):
        self.running = True
        self.idx = None  # re-acquire the nearest waypoint
        self.mode = 'drive'
        self.aeb_since = None
        self.low_since = None
        self.frozen_ref = None
        self.contact_scans = 0
        self.front_scans = 0
        self.stall_ref = None
        self.track_gen += 1

    def on_command(self, msg):
        if msg.data == 'go':
            self.attempts = 0
            self.go()
        elif msg.data == 'stop':
            self.running = False
            self.mode = 'drive'
        elif msg.data == 'estop':
            self.running = False
            self.mode = 'drive'
            self.stop('E-STOP')

    def event(self, text):
        self.get_logger().info(text)
        self.event_pub.publish(String(data=text))
        self.events.append(text)

    def on_amcl(self, msg):
        c = msg.pose.covariance
        self.amcl = (time.monotonic(), math.sqrt(max(c[0], 0.0) + max(c[7], 0.0)),
                     math.degrees(math.sqrt(max(c[35], 0.0))))

    def on_vesc(self, msg):
        st = msg.state
        self.vesc = (st.speed / self.gp('erpm_gain'), st.current_motor, st.duty_cycle,
                     st.voltage_input)

    def timed_step(self):
        t0 = time.perf_counter()
        try:
            self.step()
        finally:
            self.loop_ms = (time.perf_counter() - t0) * 1000.0

    def on_odom(self, msg):
        self.odom_v = msg.twist.twist.linear.x
        self.odom_w = msg.twist.twist.angular.z
        p = msg.pose.pose.position
        if self.odom_last is not None:
            self.odom_path += math.hypot(p.x - self.odom_last[0], p.y - self.odom_last[1])
        self.odom_last = (p.x, p.y)

    def on_imu(self, msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        self.imu = (a.x, a.y, w.z)

    def log_row(self):
        """One row of the run record, only while something is happening."""
        if not (self.running or self.mode != 'drive' or self.speed_cmd > 0.0):
            return
        pose = self.pose_seen or (None, None, None)
        path = self.run_log.write({
            'x': _num(pose[0]), 'y': _num(pose[1]), 'yaw': _num(pose[2]),
            'i': self.idx, 'off_path': _num(self.err_seen), 'mode': self.mode,
            'running': int(self.running), 'status': self.status,
            'v_want': _num(self.v_want), 'cmd_v': _num(self.cmd[0]),
            'v_plan': _num(self.v_ref[self.idx]) if self.idx is not None else '',
            'zone': self.zone[self.idx] if self.idx is not None else '',
            'v_odom': _num(self.odom_v),
            'ax': _num(self.imu[0]) if self.imu else '', 'ay': _num(self.imu[1]) if self.imu else '',
            'wz': _num(self.imu[2]) if self.imu else '',
            'cmd_steer': _num(self.cmd[1]), 'offset': _num(self.offset),
            'goal': _num(self.plan.get('goal')), 'n_obs': self.plan.get('n_obs', ''),
            'skew': _num(self.skew), 'n_clusters': self.plan.get('n_clusters', ''),
            'n_free': self.plan.get('n_free', ''), 'n_cand': self.plan.get('n_cand', ''),
            'fit': _num(self.fit), 'corrections': self.corrections,
            'attempts': self.attempts, 'n_contact': len(self.contact_xy),
            'n_contact_front': len(self.contact_front),
            'scan_change': _num(self.scan_change),
            'frozen_s': _num(time.monotonic() - self.frozen_since),
            **self.debug_cols(),
            'event': ' / '.join(self.events)})
        self.events = []
        if path:
            self.get_logger().info(f'run log: {path}')

    def debug_cols(self):
        """Columns for finding position jumps and wheel spin (see run_log.py)."""
        odom = self.lookup('odom')
        try:
            mo = self.tf_buffer.lookup_transform('map', 'odom', Time())
            mo_t = mo.transform
            m_o = (mo_t.translation.x, mo_t.translation.y, yaw_from_quat(mo_t.rotation))
        except TransformException:
            m_o = None
        now = time.monotonic()
        fix, self.last_fix = self.last_fix, None
        a, v = self.amcl, self.vesc
        return {
            'pose_age': _num(self.pose_age), 'no_pose_why': self.no_pose_why,
            'odom_x': _num(odom[0]) if odom else '', 'odom_y': _num(odom[1]) if odom else '',
            'odom_yaw': _num(odom[2]) if odom else '',
            'map_odom_x': _num(m_o[0]) if m_o else '', 'map_odom_y': _num(m_o[1]) if m_o else '',
            'map_odom_yaw': _num(m_o[2]) if m_o else '',
            'amcl_age': _num(now - a[0]) if a else '', 'amcl_std': _num(a[1]) if a else '',
            'amcl_std_deg': _num(a[2]) if a else '',
            'fix_cm': _num(fix[0]) if fix else '', 'fix_deg': _num(fix[1]) if fix else '',
            'loop_ms': _num(self.loop_ms), 'scan_age': _num(self.scan_age),
            'v_wheel': _num(v[0]) if v else '', 'motor_a': _num(v[1]) if v else '',
            'duty': _num(v[2]) if v else '', 'batt_v': _num(v[3]) if v else '',
            'v_limit': self.v_limit}

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = 'map'
        for x, y in self.xy:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def on_scan(self, scan):
        self.scan = scan
        self.scan_age = (self.get_clock().now() - Time.from_msg(scan.header.stamp)).nanoseconds * 1e-9
        r = np.asarray(scan.ranges)
        ang = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < 5.0)
        xy = np.column_stack([self.laser_x + r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])])
        # drop returns from the car itself (wheels, body) so they never count as obstacles;
        # 1 cm, so a wall 1-3 cm from the bumper is still seen by AEB
        m = 0.01
        body = ((xy[:, 0] > -self.car_rear - m) & (xy[:, 0] < self.car_front + m)
                & (np.abs(xy[:, 1]) < self.car_half_width + m))
        self.scan_xy = xy[~body]
        # hit signal: points in a thin band around the front wheels and the bumper. A wall along
        # the side or behind is not a hit: the car can drive on past it
        m += self.gp('contact_band')
        # sideways only the AEB width (1 cm): a wall the front corner is passing diagonally is
        # not a hit (it reversed the car out of every escape past a wall corner, sim 2026-11-09)
        near = ((xy[:, 0] > self.gp('contact_front_x')) & (xy[:, 0] < self.car_front + m)
                & (np.abs(xy[:, 1]) < self.aeb_half_width))
        self.contact_xy = xy[near & ~body]
        self.contact_front = self.contact_xy[self.contact_xy[:, 0] > self.car_front]
        enough = len(self.contact_xy) >= self.gp('contact_points')
        self.contact_scans = self.contact_scans + 1 if enough else 0
        enough = len(self.contact_front) >= self.gp('contact_points')
        self.front_scans = self.front_scans + 1 if enough else 0
        # logged only: the scan stays the same as a reference taken when it last changed
        now = time.monotonic()
        if self.frozen_ref is None or len(self.frozen_ref) != len(r):
            self.frozen_ref, self.frozen_since, self.scan_change = r, now, 0.0
            return
        both = np.isfinite(r) & np.isfinite(self.frozen_ref)
        moved = np.abs(r[both] - self.frozen_ref[both]) > self.gp('frozen_change')
        self.scan_change = float(moved.mean()) if moved.size else 0.0
        if self.scan_change > self.gp('frozen_fraction'):
            self.frozen_ref, self.frozen_since = r, now

    def rays(self, scan, step):
        """scan_rays without the returns from the car body (they are not on the map)."""
        r, a = scan_rays(scan, step=step)
        x, y = self.laser_x + r * np.cos(a), r * np.sin(a)
        m = 0.01
        keep = ~((x > -self.car_rear - m) & (x < self.car_front + m)
                 & (np.abs(y) < self.car_half_width + m))
        r, a, x, y = r[keep], a[keep], x[keep], y[keep]
        if self.gp('scan_deskew') and scan.time_increment > 0.0 and len(r):
            x, y = self.deskew(scan, a, x, y)
            r, a = np.hypot(x - self.laser_x, y), np.arctan2(y, x - self.laser_x)
        return r, a

    def deskew(self, scan, a, x, y):
        """Base-link points of beams fired t_i after the scan stamp (t_i < 0: before it), moved into
        the base frame at the stamp: the car went v*t_i forward and turned w*t_i (constant v, w)."""
        v, w = self.odom_v or 0.0, self.odom_w or 0.0
        if abs(v) < 0.05 and abs(w) < 0.02:
            return x, y
        t = (np.round((a - scan.angle_min) / scan.angle_increment) * scan.time_increment
             + self.gp('scan_first_beam'))
        th = w * t
        c, s = np.cos(th), np.sin(th)
        # pose of the car at t_i relative to the stamp pose (arc approximated by the chord)
        dx, dy = v * t * np.cos(th / 2.0), v * t * np.sin(th / 2.0)
        return dx + c * x - s * y, dy + s * x + c * y

    def map_pose(self):
        """Latest map pose = AMCL's map->odom (eased in) composed with the newest odometry."""
        odom = self.lookup('odom')
        if odom is None:
            self.no_pose_why = 'no odom'
            return None
        try:
            t = self.tf_buffer.lookup_transform('map', 'odom', Time())
        except TransformException as e:
            self.no_pose_why = f'no map->odom: {str(e)[:50]}'
            return None
        now = time.monotonic()
        stamp = (t.header.stamp.sec, t.header.stamp.nanosec)
        if stamp != self.mo_stamp:                   # AMCL sent something new
            self.mo_stamp, self.mo_seen = stamp, now
        self.pose_age = now - self.mo_seen           # how long AMCL has been silent
        if self.pose_age > self.gp('pose_hold_max'):
            self.no_pose_why = f'amcl silent {self.pose_age:.2f} s'
            return None
        tr = t.transform
        target = (tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation))
        cur = self.mo_used
        blend = self.gp('pose_blend_time') or 0.0
        if (cur is None or blend <= 0.0 or self.mode != 'drive'
                or math.hypot(target[0] - cur[0], target[1] - cur[1]) > self.gp('pose_blend_max_jump')):
            cur = target
        else:
            k = min(1.0, (now - self.mo_used_t) / blend)
            dyaw = math.atan2(math.sin(target[2] - cur[2]), math.cos(target[2] - cur[2]))
            cur = (cur[0] + k * (target[0] - cur[0]), cur[1] + k * (target[1] - cur[1]), cur[2] + k * dyaw)
        self.mo_used, self.mo_used_t = cur, now
        mx, my, myaw = cur
        c, s = math.cos(myaw), math.sin(myaw)
        self.no_pose_why = ''
        return (mx + c * odom[0] - s * odom[1], my + s * odom[0] + c * odom[1],
                math.atan2(math.sin(myaw + odom[2]), math.cos(myaw + odom[2])))

    def lookup(self, parent, stamp=None):
        """Pose of base_link in `parent`: latest, or at `stamp` (e.g. the scan time)."""
        main = parent == 'map' and stamp is None
        if main and self.gp('pose_hold_max') > 0.0:
            return self.map_pose()
        try:
            t = self.tf_buffer.lookup_transform(parent, 'base_link', stamp or Time())
        except TransformException as e:
            if main:
                self.no_pose_why = f'no tf: {str(e)[:60]}'
            return None
        if stamp is None:
            age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
            if main:
                self.pose_age = age
            if age > self.pose_timeout:
                if main:
                    self.no_pose_why = f'old {age:.2f} s'
                return None
        if main:
            self.no_pose_why = ''
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation)

    def drive(self, speed, steer):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)
        self.cmd = (float(speed), float(steer))
        self.drive_pub.publish(msg)

    def stop(self, why):
        """Hard stop now: speed 0, which ackermann_to_vesc turns into brake current."""
        self.speed_cmd = 0.0
        self.status = why
        self.v_limit = why.split(' ')[0].rstrip(':')
        self.drive(0.0, 0.0)

    # ---------- geometry ----------
    def arc_obstacle(self, steer, reach, step=0.02):
        """Drive the car body (rectangle, aeb_half_width wide) forward along the arc of this
        steering, step by step, until the front bumper has gone reach - car_front. Returns
        car_front + the distance driven when it first covers a scan point, or None.

        The body, not a band around the rear-axle arc: in a tight turn that band is already ~9 cm
        to the side at the bumper and caught walls beside the front corner that the car never
        touches ("0.00 m ahead" stops, 2026-11-09). Points the body already overlaps at the start
        (alongside it, within the 1 cm margin) are not in the way either."""
        self.aeb_hit_pts = np.empty((0, 2))
        travel = reach - self.car_front
        p = self.scan_xy
        if travel <= 0.0 or len(p) == 0:
            return None
        hw, front, rear = self.aeb_half_width, self.car_front, self.car_rear + 0.01
        # only points the body can reach at all
        p = p[np.hypot(p[:, 0], p[:, 1]) < reach + hw + 0.1]
        if len(p) == 0:
            return None

        def inside(bx, by):
            return (bx > -rear) & (bx < front) & (np.abs(by) < hw)

        p = p[~inside(p[:, 0], p[:, 1])]
        if len(p) == 0:
            return None
        k = math.tan(steer) / self.wheelbase
        # only points the swept body can cover (2026-12-24: at 4.5 m/s the full check took
        # 7 ms per arc and 88 ms for the 13-arc escape search, the 25 ms loop ran 48-93 ms).
        # Straight: the band |y| < hw. Turning: the body turns about the fixed centre (0, R), so
        # it only covers radii from |R| - hw (side next to the centre, at x = 0) to the far
        # corner. The same hits as before, just without the points that can never be hit.
        if abs(k) < 1e-6:
            p = p[np.abs(p[:, 1]) < hw]
        else:
            r_turn = 1.0 / k
            rho = np.hypot(p[:, 0], p[:, 1] - r_turn)
            a = abs(r_turn)
            p = p[(rho > a - hw - 1e-6) & (rho < math.hypot(max(front, rear), a + hw) + 1e-6)]
        if len(p) == 0:
            return None
        d_all = np.arange(step, travel + step * 0.5, step)
        chunk = 25                     # steps at a time: stop at the first chunk that hits
        for j in range(0, len(d_all), chunk):
            d = d_all[j:j + chunk]
            if abs(k) < 1e-6:
                px, py, th = d, np.zeros_like(d), np.zeros_like(d)
            else:
                th = k * d
                px, py = np.sin(th) / k, (1.0 - np.cos(th)) / k
            c, s = np.cos(th)[:, None], np.sin(th)[:, None]
            dx, dy = p[None, :, 0] - px[:, None], p[None, :, 1] - py[:, None]
            hit = inside(c * dx + s * dy, -s * dx + c * dy)   # (steps, points)
            steps = hit.any(axis=1)
            if steps.any():
                first = int(np.argmax(steps))
                self.aeb_hit_pts = p[hit[first]]
                return float(front + d[first] - step)
        return None

    def escape_steer(self, steer, reach):
        """The steering closest to the wanted one whose path is free for reach, or None. Lets the
        car creep round a wall corner instead of stopping in front of it."""
        best = None
        for cand in np.linspace(-self.max_steer, self.max_steer, 13):
            if best is not None and abs(cand - steer) >= abs(best - steer):
                continue
            keep = self.aeb_hit_pts
            if self.arc_obstacle(float(cand), reach) is None:
                best = float(cand)
            self.aeb_hit_pts = keep
        return best

    def pursuit_steer(self, x, y, yaw, tx, ty):
        """Pure pursuit steering towards (tx, ty); also right for a target behind the car."""
        dx, dy = tx - x, ty - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        dist = max(math.hypot(lx, ly), 1e-3)
        return math.atan2(2.0 * self.wheelbase * ly, dist * dist)

    def clamp_steer(self, s):
        return max(-self.max_steer, min(self.max_steer, s))

    def nearest(self, x, y):
        n = len(self.xy)
        if self.idx is None:
            cand = np.arange(n)  # first fix: search everywhere
            k, self.lost_idx = self.lost_idx, None
            if k is not None and self.gp('route_prior_dist') > 0.0:
                # after a relocalization: the part of the route the car was on, if it is there
                w = (k + np.arange(-30, 60)) % n if self.closed else \
                    np.arange(max(0, k - 30), min(n, k + 60))
                if np.hypot(self.xy[w, 0] - x, self.xy[w, 1] - y).min() < \
                        self.gp('route_prior_dist'):
                    cand = w
        else:
            # search a window ahead of the last index so loops that pass close to
            # themselves do not make the index jump
            cand = (self.idx + np.arange(-10, 60)) % n if self.closed else \
                np.arange(max(0, self.idx - 10), min(n, self.idx + 60))
        d = np.hypot(self.xy[cand, 0] - x, self.xy[cand, 1] - y)
        self.idx = int(cand[np.argmin(d)])
        return self.idx, float(d.min())

    def ahead(self, i, length):
        """Waypoint indices from i forward over `length` metres, with distance along the path."""
        n = len(self.xy)
        count = min(n, int(length / max(np.median(self.seg), 1e-3)) + 2)
        idx = (i + np.arange(count)) % n if self.closed else np.arange(i, min(n, i + count))
        s = np.concatenate([[0.0], np.cumsum(self.seg[idx[:-1]])])
        return idx, s

    def shifted(self, idx, s, goal, release):
        """Line points for a bypass: shift from self.offset to goal, hold it up to `release`
        metres ahead (just past the obstacle), then come back to the line. Sideways change is
        limited to avoid_slope per metre along the path."""
        slope = self.cur_slope
        off = np.empty(len(s))
        cur = self.offset
        for k in range(len(s)):
            want = goal if s[k] <= release else 0.0
            ds = s[k] - s[k - 1] if k else 0.0
            cur += max(-slope * ds, min(slope * ds, want - cur))
            off[k] = cur
        return self.xy[idx] + self.normal[idx] * off[:, None]

    def track_widths(self):
        """Free distance from every route point to the first wall or unknown cell, to the left
        and to the right along its normal [m]."""
        m = self.matcher
        steps = np.arange(0.0, self.gp('track_width_max') + 1e-9, m.res / 2)
        out = []
        for sign in (1.0, -1.0):
            pts = self.xy[:, None, :] + sign * self.normal[:, None, :] * steps[None, :, None]
            u, v, ins = m._cells(pts[..., 0], pts[..., 1])
            blocked = ~ins
            blocked[ins] = m.img[v[ins], u[ins]] < 250       # wall (0) or unknown (205)
            first = np.where(blocked.any(1), blocked.argmax(1), len(steps) - 1)
            out.append(steps[first])
        return out[0], out[1]

    def obstacles_track(self, px, py):
        """Scan points (map frame, scan order) that form an object inside the track."""
        pts = np.column_stack([px, py])
        _, i = self.route_tree.query(pts)
        d = ((pts - self.xy[i]) * self.normal[i]).sum(1)          # left of the route is +
        infl = self.gp('track_inflation')
        inside = (d < self.d_left[i] - infl) & (d > -self.d_right[i] + infl)
        wd = self.matcher.wall_dist(px, py)
        self.skew = float(np.clip(np.median(wd) * self.gp('skew_gain'), 0.0, self.gp('skew_max')))
        inside &= wd > self.gp('obstacle_min_map_dist') + self.skew
        q = pts[inside]
        self.n_clusters = 0
        if len(q) == 0:
            return None
        cut = np.flatnonzero(np.hypot(*np.diff(q, axis=0).T) > self.gp('obs_cluster_gap')) + 1
        keep = []
        for c in np.split(q, cut):
            if len(c) < self.gp('obs_min_points'):
                continue
            if np.hypot(*(c.max(0) - c.min(0))) > self.gp('obs_max_size'):
                continue
            keep.append(c)
        self.n_clusters = len(keep)
        return np.vstack(keep) if keep else None

    def obstacles_map(self, x, y, yaw):
        """Scan points (map frame) that are obstacles, by obstacle_filter."""
        if len(self.scan_xy) == 0:
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + c * self.scan_xy[:, 0] - s * self.scan_xy[:, 1]
        py = y + s * self.scan_xy[:, 0] + c * self.scan_xy[:, 1]
        if self.gp('obstacle_filter') == 'track':
            return self.obstacles_track(px, py)
        wd = self.matcher.wall_dist(px, py)
        self.skew = float(np.clip(np.median(wd) * self.gp('skew_gain'), 0.0, self.gp('skew_max')))
        new = wd > self.gp('obstacle_min_map_dist') + self.skew
        if not new.any():
            return None
        return np.column_stack([px[new], py[new]])

    def trail_gap_ahead(self, i, x, y):
        """Distance from the bumper along the route to the nearest obstacle point in the lane
        of the followed line, or None."""
        obs = getattr(self, 'last_obs', None)
        if obs is None or len(obs) == 0:
            return None
        _, j = self.route_tree.query(obs)
        d = ((obs - self.xy[j]) * self.normal[j]).sum(1)
        in_lane = np.abs(d - self.offset) < self.gp('trail_lane')
        if not in_lane.any():
            return None
        n = len(self.xy)
        ahead = (j[in_lane] - i) % n if self.closed else j[in_lane] - i
        ahead = ahead[(ahead >= 0) & (ahead < n // 2)]
        if len(ahead) == 0:
            return None
        return float(ahead.min() * np.median(self.seg) - self.car_front)

    def gap_heading(self):
        """Steering angle towards the middle of the widest free sector ahead, or None."""
        p = self.scan_xy
        if len(p) == 0:
            return None
        ang = np.degrees(np.arctan2(p[:, 1], p[:, 0] - self.laser_x))
        rng = np.hypot(p[:, 0] - self.laser_x, p[:, 1])
        fov = self.gp('ftg_fov_deg')
        bins = np.arange(-fov, fov + 1e-9, 1.0)
        near = np.full(len(bins), np.inf)
        k = np.round(ang + fov).astype(int)
        ok = (k >= 0) & (k < len(bins))
        np.minimum.at(near, k[ok], rng[ok])
        free = near > self.gp('ftg_min_range')
        best, run = None, None
        for b in range(len(bins) + 1):
            if b < len(bins) and free[b]:
                run = b if run is None else run
            elif run is not None:
                if best is None or b - run > best[1] - best[0]:
                    best = (run, b)
                run = None
        if best is None:
            return None
        aim = math.radians(bins[(best[0] + best[1] - 1) // 2])
        return self.clamp_steer(math.atan2(2.0 * self.wheelbase * math.sin(aim), 1.0))

    def aeb_reach(self, v):
        """Arc length from base_link the AEB checks at speed v: bumper + stopping distance.
        The measured speed counts too: after an escape cut the command to 0.7 m/s the car still
        rolled at 2-3 m/s, the reach shrank to 16 cm and it hit a cone (2026-11-11)."""
        v = max(v, getattr(self, 'odom_v', None) or 0.0, 0.0)
        return self.car_front + self.aeb_base + v * self.aeb_delay + v * v / (2.0 * self.aeb_decel)

    def turn_speed(self, steer, zone=''):
        """Fastest speed the car can take the turn of this steering at (steer_alat; in a
        full-throttle zone boost_steer_alat)."""
        a = self.gp('boost_steer_alat' if zone == BOOST else 'steer_alat')
        k = abs(math.tan(steer)) / self.wheelbase
        return math.inf if a <= 0.0 or k < 1e-6 else math.sqrt(a / k)

    def escape_speed(self):
        """Speed for escapes into free space: faster while the pose is good (the steering it
        aims with comes from the route), the lowest speed otherwise."""
        good = self.fit is not None and self.fit >= self.gp('aeb_escape_fit')
        return max(self.gp('aeb_escape_speed'), self.min_speed) if good else self.min_speed

    def aeb_clear(self, now):
        """The arc is free this cycle. The hold timer only starts over once it has stayed free
        for a while: a single free cycle (the steering swinging the arc off a wall) reset it on
        every try, and the back-off never came (2026-11-09 log, car on a wall for 10 s)."""
        if self.aeb_since is not None and now - self.aeb_last > self.gp('aeb_clear_time'):
            self.aeb_since = None

    def aeb_stop(self, steer, hit, x, y, yaw):
        """AEB stop; held for aeb_backoff_after in front of a map wall, back off a little instead."""
        now = time.monotonic()
        if self.gp('aeb_escape'):
            # the wanted arc is blocked: if another steering is free a little way, creep along it
            # at the lowest speed and look again next cycle (the wall corner passes by)
            hit_pts = self.aeb_hit_pts
            v_esc = self.escape_speed()
            reach = max(self.aeb_reach(max(self.speed_cmd, self.floor(v_esc, self.max_steer))),
                        self.car_front + self.gp('aeb_escape_dist'))
            alt = self.escape_steer(steer, reach)
            self.aeb_hit_pts = hit_pts
            if alt is not None:
                # the free arc was checked for the stopping distance of the current speed: with a
                # good pose keep that speed (only what the new steering can turn at), do not drop
                # to the escape speed. Dropping to 1.2 m/s at every obstacle on a straight and
                # speeding up again cost most of the straights (2026-11-15: 4.2 planned, 2.1 run)
                keep = min(self.speed_cmd, self.turn_speed(alt))
                if self.gp('escape_keep_speed') and v_esc > self.min_speed and keep > v_esc:
                    self.speed_cmd = keep
                    self.v_limit = 'escape:keep'
                elif self.speed_cmd > v_esc and self.gp('aeb_brake_decel') > 0.0:
                    # down to the escape speed at aeb_brake_decel, not in one step: 4.3 -> 0.67 m/s
                    # at once locked the wheels (2026-12-22). Safe: the escape arc was checked free
                    # for the stopping distance of the current speed, and is checked every cycle
                    v_now = min(self.speed_cmd, getattr(self, 'odom_v', None) or self.speed_cmd)
                    self.speed_cmd = max(v_esc, v_now - self.gp('aeb_brake_decel') * self.dt)
                    self.v_limit = 'escape'
                else:
                    self.speed_cmd = min(self.speed_cmd, v_esc) if self.speed_cmd > v_esc else self.ramp(v_esc)
                    self.v_limit = 'escape'
                v = self.floor(self.speed_cmd, alt)
                self.status = (f'AEB escape: st {alt:+.2f} instead of {steer:+.2f} '
                               f'(blocked {hit - self.car_front:.2f} m ahead)')
                self.drive(v, alt)
                self.record_trail()
                return
        self.aeb_since = self.aeb_since or now
        self.aeb_last = now
        if (now - self.aeb_since >= self.gp('aeb_backoff_after')
                and self.on_wall(self.aeb_hit_pts, x, y, yaw) >= self.gp('contact_points')
                and self.start_backoff(steer, f'벽 앞에서 AEB {self.gp("aeb_backoff_after"):.1f}초 정지')):
            self.aeb_since = None
            return
        if self.aeb_slow_down(steer, hit):
            return
        return self.stop(f'AEB obstacle {hit - self.car_front:.2f} m ahead of bumper')

    def aeb_slow_down(self, steer, hit):
        """Brake for an AEB hit at aeb_brake_decel by motor speed control, keeping the steering,
        when that still stops in time: the full brake current at speed locks the wheels, the car
        slides and steers no more. False (the caller brakes fully) when it would not stop in time,
        near walking pace, or with aeb_brake_decel 0."""
        a = self.gp('aeb_brake_decel')
        v = max(self.speed_cmd, getattr(self, 'odom_v', None) or 0.0)
        gap = hit - self.car_front - self.aeb_base
        if a <= 0.0 or v <= self.min_speed or v * self.aeb_delay + v * v / (2.0 * a) > gap:
            return False
        # from the lower of command and wheel speed: commanding above the car's speed would not
        # brake at all, far below it brakes as hard as speed 0
        v_next = min(self.speed_cmd, v) - a * self.dt
        if v_next < self.min_speed:
            return False
        self.speed_cmd = v_next
        self.v_limit = 'AEB'
        self.status = f'AEB braking {v:.1f} m/s, obstacle {hit - self.car_front:.2f} m ahead of bumper'
        self.drive(v_next, steer)
        return True

    def start_backoff(self, steer, why):
        """Back up until a forward way is free (aeb_backoff_dist..aeb_backoff_max_dist), wheels
        turned against `steer` so the nose swings towards it. False if it may not (reversing
        off, no odometry, aeb_backoff_max back-offs in a row already)."""
        odom = self.lookup('odom')
        if (not self.gp('reverse_enabled') or odom is None
                or self.backoffs >= self.gp('aeb_backoff_max')):
            return False
        self.backoffs += 1
        self.backoff_at = odom
        self.rev_steer_override = -math.copysign(self.max_steer, steer) if abs(steer) > 0.02 else 0.0
        self.rev_dist_override = self.gp('aeb_backoff_dist')
        self.rev_want_steer = steer
        self.skip_search, self.rev_blind = True, True
        self.mode = 'reverse'
        self.rev_start, self.rev_t0, self.rev_last = None, time.monotonic(), odom
        self.event(f'{why} → 앞길이 열릴 때까지 후진 ({self.rev_dist_override * 100:.0f}~'
                   f'{self.gp("aeb_backoff_max_dist") * 100:.0f} cm), 조향 {self.rev_steer_override:+.2f} '
                   f'({self.backoffs}/{self.gp("aeb_backoff_max")})')
        return True

    def trail_or_escape(self, i, x, y, yaw, v_ref, now):
        """No shift is free: drive the current line behind the obstacle, keeping trail_gap;
        after ftg_after seconds stopped, steer into the widest gap at the lowest speed."""
        if now < getattr(self, 'ftg_until', 0.0):
            steer = self.gap_heading()
            if steer is not None:
                v_esc = self.ramp(self.escape_speed())
                hit = self.arc_obstacle(steer, self.aeb_reach(self.floor(v_esc, steer)))
                if hit is None:
                    v = self.floor(v_esc, steer)
                    self.speed_cmd = v_esc
                    self.status = f'FTG: escaping towards the widest gap, st {steer:+.2f}'
                    self.drive(v, steer)
                    self.record_trail()
                    return
            self.ftg_until = 0.0
            # no free gap from here (2026-11-11: 28 s against a wall, FTG every 1.5 s): back up
            # until a way forward opens, turning towards the widest gap if there is one
            if self.start_backoff(steer if steer is not None else 0.0, '장애물 앞에 빈 틈이 없음'):
                return self.stop('reverse: no gap ahead')
        gap = self.trail_gap_ahead(i, x, y)
        v = v_ref if gap is None else max(0.0, min(v_ref, self.gp('trail_gain') * (gap - self.gp('trail_gap'))))
        if v < self.min_speed * 0.5:
            self.trail_stop_since = getattr(self, 'trail_stop_since', None) or now
            if now - self.trail_stop_since > self.gp('ftg_after'):
                self.trail_stop_since = None
                self.ftg_until = now + self.gp('ftg_time')
                self.event('장애물 뒤에서 오래 막힘 → 가장 넓은 빈 방향으로 빠져나가기')
            gap_txt = 'none' if gap is None else f'{gap:.2f} m'
            return self.stop(f'TRAILING: stopped behind the obstacle, gap {gap_txt}')
        self.trail_stop_since = None
        idx, _ = self.ahead(i, self.ld_min + self.ld_gain * v + 1.0)
        line = self.xy[idx] + self.normal[idx] * self.offset
        d = np.hypot(line[:, 0] - x, line[:, 1] - y)
        ld = self.ld_min + self.ld_gain * v
        k = int(np.argmax(d >= ld)) if (d >= ld).any() else len(line) - 1
        steer = self.clamp_steer(self.pursuit_steer(x, y, yaw, *line[k]))
        hit = self.arc_obstacle(steer, self.aeb_reach(self.floor(self.ramp(v), steer) if v > 0 else 0.0))
        if hit is not None:
            return self.aeb_stop(steer, hit, x, y, yaw)
        self.speed_cmd = self.ramp(v)
        out = self.floor(self.speed_cmd, steer) if self.speed_cmd > 0 else 0.0
        self.status = f'TRAILING: gap {gap if gap is not None else float("nan"):.2f} m, v {out:.2f}'
        self.drive(out, steer)
        if out > 0.0:
            self.record_trail()

    def choose_offset(self, i, x, y, yaw):
        """Smallest sideways shift whose path ahead is free; None if every shift is blocked."""
        v = max(getattr(self, 'v_plan', self.min_speed), self.min_speed)
        horizon = self.gp('avoid_horizon')
        if self.gp('avoid_time') > 0.0:
            horizon = min(max(horizon, v * self.gp('avoid_time')), self.gp('avoid_horizon_max'))
        self.cur_slope = self.gp('avoid_slope')
        if self.gp('avoid_lat_speed') > 0.0:
            self.cur_slope = min(self.cur_slope, self.gp('avoid_lat_speed') / v)
        idx, s = self.ahead(i, horizon)
        clear, m = self.gp('avoid_clearance'), self.gp('avoid_max_offset')
        obs = self.obstacles_map(x, y, yaw)
        tree, release = None, -1.0
        if obs is not None:
            tree = cKDTree(obs)
            # obstacles that can touch a shifted line: release the shift just past the last one
            line_tree = cKDTree(self.xy[idx])
            d, k = line_tree.query(obs)
            near = d < m + clear
            if near.any():
                release = float(s[k[near]].max()) + 0.5
        best, best_cost, best_line = None, float('inf'), None
        goals = np.round(np.arange(-m, m + 1e-9, 0.1), 2)
        n_free = 0
        # a shift must keep the clearance, but where the line itself runs closer to a wall it
        # only must not get closer than the line: the line is what the car is meant to drive,
        # and rejecting it would stop the car on an empty track
        line_wall = self.matcher.wall_dist(self.xy[idx, 0], self.xy[idx, 1])
        wall_limit = np.minimum(clear, line_wall) - 1e-6
        for goal in goals:
            pts = self.shifted(idx, s, goal, release)
            if (self.matcher.wall_dist(pts[:, 0], pts[:, 1]) < wall_limit).any():
                continue
            if tree is not None and np.isfinite(tree.query(pts, distance_upper_bound=clear)[0]).any():
                continue
            n_free += 1
            cost = abs(goal) + 0.5 * abs(goal - self.offset)
            if tree is not None and release > 0.0:
                room = min(float(tree.query(pts)[0].min()),
                           float(self.matcher.wall_dist(pts[:, 0], pts[:, 1]).min()))
                cost -= self.gp('avoid_room_weight') * min(room, self.gp('avoid_room_cap'))
            if cost < best_cost:
                best, best_cost, best_line = float(goal), cost, pts
        self.last_obs = obs
        self.plan = {'goal': best, 'n_obs': 0 if obs is None else len(obs),
                     'n_clusters': self.n_clusters,
                     'n_free': n_free, 'n_cand': len(goals)}
        # what the shift should be right here: the goal while the obstacle is still ahead
        here = best if best is not None and release > 0.0 else 0.0
        return best, here, best_line

    def wall_angle(self):
        """Angle of the nearest side wall relative to the car heading, in (-pi/2, pi/2]."""
        p = self.scan_xy
        side = p[(np.abs(p[:, 0]) < 1.5) & (np.abs(p[:, 1]) > self.car_half_width + 0.05)
                 & (np.abs(p[:, 1]) < 1.5)]
        if len(side) < 15:
            return 0.0
        left, right = side[side[:, 1] > 0], side[side[:, 1] < 0]
        pts = left if len(left) >= len(right) else right
        if len(pts) < 15:
            return 0.0
        q = pts - pts.mean(0)
        w, v = np.linalg.eigh(q.T @ q)
        th = math.atan2(v[1, -1], v[0, -1])
        while th > math.pi / 2:
            th -= math.pi
        while th <= -math.pi / 2:
            th += math.pi
        return th

    def rear_blocked(self):
        """Something within 0.3 m behind the rear bumper, in the car's width (what the LiDAR
        can see of it: the area right behind is a blind spot)."""
        p = self.scan_xy
        if len(p) == 0:
            return False
        behind = (p[:, 0] < -self.car_rear) & (p[:, 0] > -self.car_rear - 0.3)
        return bool((behind & (np.abs(p[:, 1]) < self.car_half_width + 0.1)).any())

    # ---------- speed ----------
    def ramp(self, target, zone='', steer=0.0):
        """Next speed command. Never commands the cogging band below min_speed: starting
        jumps to min_speed, stopping slows down by motor speed control to min_speed and
        then drops to 0 (brake). zone: the route's 'boost' / 'brake' zone at the car, where it
        speeds up at boost_accel / slows down at brake_decel. In a boost zone the speed-up
        grows from accel at full lock to boost_accel with the steering centred, smoothly
        (no jump as the wheel comes back, the full value right at the centre)."""
        cur = self.speed_cmd
        accel, decel = self.accel, self.stop_decel
        if zone == BOOST:
            s = min(abs(steer) / self.max_steer, 1.0)
            accel += (self.gp('boost_accel') - accel) * (1.0 - s) ** 2 * (1.0 + 2.0 * s)
        elif zone == BRAKE:
            decel = self.gp('brake_decel')
        if target == 0.0:
            if cur <= self.min_speed + 1e-6:
                return 0.0
            return max(self.min_speed, cur - self.stop_decel * self.dt)
        if cur < self.min_speed:
            return self.min_speed
        if target > cur:
            return min(target, cur + accel * self.dt)
        return max(target, cur - decel * self.dt)

    def preview_speed(self, i):
        """CSV speed to aim for at waypoint i, looking speed_preview seconds ahead."""
        here = self.v_ref[i]
        t = self.gp('speed_preview')
        if t <= 0.0:
            return here
        idx, _ = self.ahead(i, max(self.speed_cmd, here) * t)
        window = self.v_ref[idx]
        # slower ahead: aim for the slowest one now. Faster ahead and nothing slower: go for it
        return window.min() if window.min() < here else window[-1]

    def floor(self, v, steer):
        return math.copysign(max(abs(v), self.min_speed + self.min_speed_per_rad * abs(steer)), v)

    # ---------- recovery ----------
    def match_rays(self, scan, step, pose, obs=None):
        """rays() without the returns from detected obstacles (obstacle points in the map
        frame, from the last plan), placed with `pose`. Keeps all rays if that would drop more
        than half of them: then the "obstacles" are walls seen from a wrong pose."""
        r, a = self.rays(scan, step)
        margin = self.gp('match_obstacle_margin')
        if obs is None:
            obs = self.last_obs
        if margin <= 0.0 or obs is None or len(obs) == 0 or len(r) == 0:
            return r, a
        x, y, yaw = pose
        bx, by = self.laser_x + r * np.cos(a), r * np.sin(a)
        c, s = math.cos(yaw), math.sin(yaw)
        pts = np.column_stack([x + c * bx - s * by, y + s * bx + c * by])
        near = np.isfinite(cKDTree(obs).query(pts, distance_upper_bound=margin)[0])
        if near.sum() > len(r) // 2:
            return r, a
        return r[~near], a[~near]

    def update_fit(self, x, y, yaw):
        now = time.monotonic()
        if self.matcher is None or self.scan is None or now - self.last_fit_t < 0.2:
            return
        self.last_fit_t = now
        # the pose when the scan was taken: at 1 m/s a pose a scan-period newer is cm off
        at_scan = self.lookup('map', Time.from_msg(self.scan.header.stamp)) or (x, y, yaw)
        obs = self.last_obs
        self.fit = self.matcher.fit(*at_scan, *self.match_rays(self.scan, 3, at_scan, obs))
        self.store_trail()
        if self.fit >= self.gp('jump_trust_fit') and self.mode == 'drive':
            odom = self.lookup('odom', Time.from_msg(self.scan.header.stamp))
            if odom is not None:
                self.trust, self.far_cuts = (at_scan, odom, self.odom_path), 0
        if self.fit < self.gp('lost_fit'):
            self.low_since = self.low_since or now
        else:
            self.low_since = None
        if self.fit < self.gp('track_fit') and not self.tracking and self.gp('drift_fix_enabled'):
            self.tracking = True
            threading.Thread(target=self._track, args=(self.scan, at_scan, self.track_gen, obs),
                             daemon=True).start()

    def _track(self, scan, at_scan, gen, obs=None):
        r, a = self.match_rays(scan, 3, at_scan, obs)
        res = self.matcher.local_search(*at_scan, r, a, radius=self.gp('track_radius'),
                                        yaw_range_deg=self.gp('track_yaw_deg'))
        self.track_result = (gen, self.matcher.fit(*res[1:], r, a), at_scan, res[1:])

    def apply_track(self, x, y, yaw):
        """Correct AMCL on the fly with the result of _track; the car keeps driving."""
        if self.track_result is None:
            return
        gen, fit, (sx, sy, syaw), (bx, by, byaw) = self.track_result
        self.track_result, self.tracking = None, False
        # a result from before a stop or a relocalization belongs to a pose AMCL no longer has
        if gen != self.track_gen or fit < self.gp('accept_fit') or self.fit is None \
                or fit <= self.fit:
            return
        if (math.hypot(bx - sx, by - sy) > self.gp('track_max_jump')
                and self.fit >= self.gp('track_ok_fit')):
            self.get_logger().info(
                f'drift fix refused: {math.hypot(bx - sx, by - sy) * 100:.0f} cm with the fit '
                f'already {self.fit * 100:.0f}% (look-alike lane?)')
            return
        # the search used an older scan: move the pose now by the same correction
        dyaw = math.atan2(math.sin(byaw - syaw), math.cos(byaw - syaw))
        c, s = math.cos(dyaw), math.sin(dyaw)
        nx = bx + c * (x - sx) - s * (y - sy)
        ny = by + s * (x - sx) + c * (y - sy)
        msg = initial_pose_msg(self, nx, ny, yaw + dyaw)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.005
        self.pose_pub.publish(msg)
        self.nudge_amcl(force=True)       # a slow or standing car would not update AMCL otherwise
        self.corrections += 1
        self.last_fix = (math.hypot(bx - sx, by - sy) * 100.0, math.degrees(dyaw))
        self.low_since = None
        self.last_fit_t = time.monotonic() + 0.3   # give AMCL a moment before judging again
        self.get_logger().info(
            f'drift fix #{self.corrections}: {math.hypot(bx - sx, by - sy) * 100:.0f} cm '
            f'{math.degrees(dyaw):+.1f} deg, fit {self.fit * 100:.0f}% -> {fit * 100:.0f}%')

    def on_wall(self, pts, x, y, yaw):
        """How many of these base_link points lie at a map wall."""
        if len(pts) == 0:
            return 0
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + c * pts[:, 0] - s * pts[:, 1]
        py = y + s * pts[:, 0] + c * pts[:, 1]
        return int((self.matcher.wall_dist(px, py) < self.gp('contact_wall_dist')).sum())

    def stalled(self):
        """True when the car has been told to go forward but odom has not moved for stall_time."""
        odom = self.lookup('odom')
        now = time.monotonic()
        if odom is None or self.speed_cmd <= 0.0:
            self.stall_ref = None
            return False
        if self.stall_ref is None or math.hypot(odom[0] - self.stall_ref[0],
                                                odom[1] - self.stall_ref[1]) > self.gp('stall_dist'):
            self.stall_ref = (odom[0], odom[1], now)
            return False
        return now - self.stall_ref[2] > self.gp('stall_time')

    def hit_reason(self, x, y, yaw):
        """Why the LiDAR says the car hit a map wall, or None: a wall right in front of the
        bumper, or the front wheels at a wall while the car cannot get on."""
        stalled = self.stalled()
        need = self.gp('contact_points')
        if self.front_scans >= 2:
            n = self.on_wall(self.contact_front, x, y, yaw)
            if n >= need:
                return f'범퍼가 벽에 닿음: 라이다 점 {n}개'
        if self.contact_scans >= 2 and stalled:
            n = self.on_wall(self.contact_xy, x, y, yaw)
            if n >= need:
                return f'앞바퀴가 벽에 걸려 못 나감: 라이다 점 {n}개'
        return None

    def way_free(self, pose):
        """Nothing on the line ahead or right at the body: driving on is worth a try."""
        x, y, yaw = pose
        i, _ = self.nearest(x, y)
        goal, _, _ = self.choose_offset(i, x, y, yaw)
        reach = self.aeb_reach(max(self.v_ref[i], self.min_speed))
        return goal is not None and self.contact_scans == 0 and self.arc_obstacle(0.0, reach) is None

    def note_progress(self):
        """Attempts only start over once the car has driven back past where it got stuck, plus
        progress_dist; otherwise a car stuck at the same spot would back up and retry forever."""
        if self.recovered_at is None or self.trouble_at is None:
            return
        odom = self.lookup('odom')
        if odom is None:
            return
        rx, ry = self.recovered_at[:2]
        backed = math.hypot(self.trouble_at[0] - rx, self.trouble_at[1] - ry)
        if math.hypot(odom[0] - rx, odom[1] - ry) > backed + self.gp('progress_dist'):
            self.attempts = 0
            self.recovered_at = None
            self.wait_since = None

    def start_recovery(self, reason, hit=False):
        """hit: back out of a wall (only called with reverse_enabled). Otherwise the pose is
        lost: find it again where the car stands, never backing up for that."""
        self.running = False
        self.track_gen += 1
        self.recovered_at = None
        if self.idx is not None:
            self.lost_idx = self.idx
        self.stop(f'LOST: {reason}')
        if not hit:
            self.mode = 'search'
            self.event(f'위치 틀어짐 ({reason}) → 제자리에서 위치 재설정')
            return
        if self.attempts >= self.gp('max_attempts'):
            # backing up has not helped: no more blind reversing, but do not give up either
            self.mode = 'wait'
            self.wait_t0 = time.monotonic()
            self.wait_since = self.wait_since or self.wait_t0
            self.event(f'후진 {self.attempts}번으로도 못 빠져나옴 ({reason}) → 길이 열릴 때까지 대기')
            return
        self.attempts += 1
        odom = self.lookup('odom')
        self.trouble_at = odom
        # with the scan still fitting the map the pose is fine: back up and drive on at once
        self.skip_search = self.fit is not None and self.fit >= self.gp('resume_fit')
        tries = f'(시도 {self.attempts}/{self.gp("max_attempts")})'
        if odom is None:
            self.mode = 'wait'
            self.wait_t0 = time.monotonic()
            self.wait_since = self.wait_since or self.wait_t0
            self.event(f'{reason} → 오도메트리가 없어 후진하지 못하고 대기 {tries}')
            return
        # right after a start there is no driven track yet: back straight out a short way
        self.rev_blind = len(self.trail) < 3
        self.mode = 'reverse'
        self.rev_start, self.rev_t0, self.rev_last = None, time.monotonic(), odom
        then = '바로 재출발' if self.skip_search else '위치 재설정 후 출발'
        self.event(f'{reason} → 지나온 길로 후진, {then} {tries}')

    def step_wait(self, pose):
        self.drive(0.0, 0.0)
        now = time.monotonic()
        self.status = f'waiting for a free way {now - self.wait_since:.1f} s'
        if now - self.wait_since > self.gp('retry_wait'):
            self.event('대기 시간 초과 → 복구를 처음부터 다시 시도')
            self.attempts = 0
            self.wait_since = None
            self.go()
        elif now - self.wait_t0 > 0.5 and pose is not None and self.way_free(pose):
            self.go()

    def record_trail(self):
        odom = self.lookup('odom')
        if odom is None:
            return
        if not self.trail or math.hypot(odom[0] - self.trail[-1][0], odom[1] - self.trail[-1][1]) > 0.05:
            self.trail.append(odom[:2])
            del self.trail[:-200]

    def step_reverse(self):
        odom = self.lookup('odom')
        if odom is None:
            return self.stop('reverse: no odom')
        ox, oy, oyaw = odom
        if self.rev_start is None:
            # come to rest first: reversing into a car still rolling forward is hard on the
            # drivetrain, and the distance backed up must not count the roll-out
            now = time.monotonic()
            rolling = math.hypot(ox - self.rev_last[0], oy - self.rev_last[1]) > 0.005
            self.rev_last = odom
            waited = now - self.rev_t0
            if (waited < self.gp('reverse_settle') or rolling) and waited < self.gp('reverse_settle_max'):
                return self.stop('braking before reverse')
            self.rev_start, self.rev_t0 = odom, now
        moved = math.hypot(ox - self.rev_start[0], oy - self.rev_start[1])
        while self.trail and math.hypot(ox - self.trail[-1][0], oy - self.trail[-1][1]) < 0.3:
            self.trail.pop()
        why = None
        # without a driven track the space behind was never seen free: never back up further
        far = self.gp('reverse_dist') * (1 if self.rev_blind else self.attempts)
        if self.rev_dist_override is not None:
            far = self.rev_dist_override
        if self.rev_dist_override is not None:
            # AEB back-off: at least the minimum, then on until a steering forward is free
            far = self.gp('aeb_backoff_max_dist')
            if moved >= self.rev_dist_override and self.escape_steer(
                    self.rev_want_steer, self.car_front + self.gp('aeb_escape_dist')) is not None:
                far = moved
        if moved >= far:
            why = f'{moved:.2f} m'
        elif time.monotonic() - self.rev_t0 > self.gp('reverse_timeout'):
            why = 'timeout'
        elif not self.trail and not self.rev_blind:
            why = 'end of track'
        elif self.rear_blocked():
            why = 'something behind'
        if why:
            self.stop(f'reverse done ({why})')
            self.rev_dist_override = self.rev_steer_override = None
            if self.skip_search:
                self.event(f'후진 완료 ({why}) → 재출발')
                self.recovered_at = odom
                self.go()
            else:
                self.mode = 'search'
            return
        # retrace the track, turning towards parallel with the side wall
        steer = -self.gp('align_gain') * self.wall_angle()
        if self.trail:
            tx, ty = self.trail[-1]
            steer += self.pursuit_steer(ox, oy, oyaw, tx, ty)
        if self.rev_steer_override is not None:
            steer = self.rev_steer_override
        steer = self.clamp_steer(steer)
        v = self.floor(-self.gp('reverse_speed'), steer)
        self.status = f'reverse {moved:.2f} m st {steer:+.2f}'
        self.drive(v, steer)

    def creep(self):
        """Roll slowly into the widest free gap ahead while the pose is searched; stop when the
        arc is not free or there is no gap. search_drive_speed 0: stand still as before."""
        v_set = self.gp('search_drive_speed')
        steer = self.gap_heading() if v_set > 0.0 else None
        if steer is None:
            self.speed_cmd = 0.0
            return self.drive(0.0, 0.0)
        v = self.ramp(v_set)
        if self.arc_obstacle(steer, self.aeb_reach(self.floor(v, steer))) is not None:
            self.speed_cmd = 0.0
            return self.drive(0.0, 0.0)
        self.speed_cmd = v
        self.drive(self.floor(v, steer), steer)
        self.record_trail()

    def step_search(self, pose):
        self.creep()
        moving = self.gp('search_drive_speed') > 0.0
        if self.search_result is None and not self.searching:
            # standing: use a scan taken after the car has come to rest. Rolling: the newest
            if self.search_wait is None and not moving:
                self.search_wait = self.get_clock().now() + rclpy.duration.Duration(
                    seconds=self.gp('search_settle'))
                self.status = 'stopping to look around...'
                return
            if self.scan is None or (self.search_wait is not None
                                     and Time.from_msg(self.scan.header.stamp) < self.search_wait):
                return
            self.search_wait = None
            self.searching = True
            scan = self.scan
            stamp = Time.from_msg(scan.header.stamp)
            guess = self.lookup('map', stamp) or pose
            self.search_guess = guess
            self.search_odom = self.lookup('odom', stamp)
            self.search_yaw = self.predicted_yaw(self.search_odom)
            threading.Thread(target=self._search, args=(scan, guess, self.lost_idx,
                                                        self.reach(), self.trail_rays(scan)),
                             daemon=True).start()
            self.status = 'relocalizing...'
            return
        if self.search_result is None:
            return
        fit, x, y, yaw = self.search_result
        self.search_result, self.searching = None, False
        if fit < self.gp('resume_fit') and self.same_pose(self.search_guess, (x, y, yaw)):
            self.event(f'위치는 그대로 맞음 (맵과 {fit * 100:.0f}%, 주변이 맵과 다른 구간) → 재출발')
            self.quiet_from = self.lookup('odom')
            self.recovered_at = self.quiet_from
            return self.go()
        if fit < self.gp('resume_fit'):
            return self.start_recovery(f'맞는 위치를 못 찾았어요 (맞음 {fit * 100:.0f}%)')
        x, y, yaw = self.carry_on(x, y, yaw, self.search_odom)
        for _ in range(2):
            self.pose_pub.publish(initial_pose_msg(self, x, y, yaw))
        self.reloc_put = ((x, y, yaw), self.lookup('odom'))
        self.nudge_amcl(force=True)
        now = time.monotonic()
        self.mode, self.verify_at = 'verify', now + self.gp('verify_time')
        self.verify_until = now + self.gp('verify_max')
        self.status = f'relocalized ({x:.2f}, {y:.2f}), checking...'

    def carry_on(self, x, y, yaw, then):
        """A map pose found for the car as it was at odom pose `then`, moved on by the odom
        motion since (the car kept rolling during the search)."""
        now = self.lookup('odom')
        if then is None or now is None:
            return x, y, yaw
        c, s = math.cos(-then[2]), math.sin(-then[2])
        dx = c * (now[0] - then[0]) - s * (now[1] - then[1])
        dy = s * (now[0] - then[0]) + c * (now[1] - then[1])
        c, s = math.cos(yaw), math.sin(yaw)
        return x + c * dx - s * dy, y + s * dx + c * dy, yaw + now[2] - then[2]

    def store_trail(self):
        """Keep the current scan in the odom frame once per trail_step of driving."""
        keep = self.gp('trail_len')
        if keep <= 0.0 or self.scan is None:
            return
        if self.scan_trail and self.odom_path - self.scan_trail[-1][0] < self.gp('trail_step'):
            return
        od = self.lookup('odom', Time.from_msg(self.scan.header.stamp))
        if od is None:
            return
        r, a = self.rays(self.scan, 6)
        bx, by = self.laser_x + r * np.cos(a), r * np.sin(a)
        c, s = math.cos(od[2]), math.sin(od[2])
        self.scan_trail.append((self.odom_path, np.column_stack([od[0] + c * bx - s * by,
                                                            od[1] + s * bx + c * by])))
        while self.scan_trail and self.odom_path - self.scan_trail[0][0] > keep:
            self.scan_trail.popleft()

    def trail_rays(self, scan):
        """The kept trail points as (range, angle) from the LiDAR at `scan`'s stamp, or None."""
        if self.gp('trail_len') <= 0.0 or len(self.scan_trail) < 2:
            return None
        od = self.lookup('odom', Time.from_msg(scan.header.stamp))
        if od is None:
            return None
        pts = np.vstack([p for _, p in self.scan_trail])
        n = self.gp('trail_points')
        if len(pts) > n:
            pts = pts[np.linspace(0, len(pts) - 1, n).astype(int)]
        c, s = math.cos(od[2]), math.sin(od[2])
        dx, dy = pts[:, 0] - od[0], pts[:, 1] - od[1]
        bx, by = c * dx + s * dy, -s * dx + c * dy
        lx = bx - self.laser_x
        return np.hypot(lx, by), np.arctan2(by, lx)

    def wrong_way(self, i, yaw):
        """Driving forward against the route direction at waypoint i for wrong_way_time."""
        lim = self.gp('wrong_way_deg')
        # right after a wrong-way relocalization the car may really face backwards: let it turn
        if lim <= 0.0 or self.mode != 'drive' or (self.odom_v or 0.0) < 0.5 \
                or self.odom_path < self.wrong_hold:
            self.wrong_since = None
            return False
        n = len(self.xy)
        t = self.xy[(i + 1) % n] - self.xy[(i - 1) % n]
        d = abs(math.atan2(math.sin(yaw - math.atan2(t[1], t[0])),
                           math.cos(yaw - math.atan2(t[1], t[0]))))
        if math.degrees(d) < lim:
            self.wrong_since = None
            return False
        now = time.monotonic()
        self.wrong_since = self.wrong_since or now
        if now - self.wrong_since <= self.gp('wrong_way_time'):
            return False
        self.wrong_since, self.wrong_hold = None, self.odom_path + 3.0
        return True

    def predicted_yaw(self, odom):
        """Map heading of the car from the last trusted pose and the odom (IMU) turn since,
        or None (nothing trusted yet, no odom, or switched off)."""
        if self.trust is None or odom is None or self.gp('imu_heading_tol_deg') <= 0.0:
            return None
        (_, _, myaw), (_, _, oyaw), _ = self.trust
        y = myaw + odom[2] - oyaw
        return math.atan2(math.sin(y), math.cos(y))

    def reach(self):
        """(x, y, yaw, radius): the trusted pose carried on by odom and how far the car can be
        from it now, or None (nothing trusted, limit off, or cut back often enough already)."""
        if self.trust is None or self.gp('jump_base') <= 0.0 \
                or self.far_cuts >= self.gp('jump_free_after'):
            return None
        odom = self.lookup('odom')
        if odom is None:
            return None
        (mx, my, myaw), (ox, oy, oyaw), path = self.trust
        # odom motion since the trusted pose, in the frame of the car then, put on the map pose
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        dx, dy = c * (odom[0] - ox) - s * (odom[1] - oy), s * (odom[0] - ox) + c * (odom[1] - oy)
        c, s = math.cos(myaw), math.sin(myaw)
        px, py = mx + c * dx - s * dy, my + s * dx + c * dy
        rad = self.gp('jump_base') + self.gp('jump_gain') * max(self.odom_path - path, 0.0)
        return px, py, myaw + odom[2] - oyaw, rad

    def _search(self, scan, guess, lost_idx=None, limit=None, trail=None):
        obs = self.last_obs
        r, a = self.rays(scan, 3) if guess is None else self.match_rays(scan, 3, guess, obs)
        # rs, as_: the scan plus the trail, to choose between places; the scan alone (r, a)
        # still decides whether a place is good enough, as before
        rs, as_ = (np.concatenate([r, trail[0]]), np.concatenate([a, trail[1]])) \
            if trail is not None else (r, a)
        both = lambda res: self.matcher.fit(*res[1:], rs, as_)  # noqa: E731
        ok = lambda res: self.matcher.fit(*res[1:], r, a) >= self.gp('accept_fit')  # noqa: E731
        near = None
        rad0 = self.gp('odom_first_radius') or 0.0
        if limit is not None and rad0 > 0.0:
            first = self.matcher.local_search(limit[0], limit[1], limit[2], rs, as_,
                                              radius=min(rad0, limit[3]), yaw_range_deg=20.0)
            # the search's fine steps can wander ~0.6 m past its radius (results came 93-102 cm
            # from the odometry pose, as far as the next lane): only an answer inside counts
            inside0 = math.hypot(first[1] - limit[0], first[2] - limit[1]) <= rad0 + 0.05
            if ok(first) and inside0:
                self.get_logger().info(
                    f'relocalize: where odometry puts the car ({self.matcher.fit(*first[1:], r, a) * 100:.0f}%, '
                    f'{math.hypot(first[1] - limit[0], first[2] - limit[1]) * 100:.0f} cm from it)')
                fit = self.matcher.fit(*first[1:], r, a)
                self.search_result = (fit,) + tuple(first[1:])
                return
        if guess is not None:
            # near the (wrong) estimate first: quick, and right when AMCL only slipped a bit.
            # Judge it by the strict fit, the soft score also likes wrong places nearby
            near = self.matcher.local_search(*guess, rs, as_)
            rad = self.gp('route_prior_dist')
            k = int(lost_idx) % len(self.xy) if lost_idx is not None else 0
            h = float(self.route_heading(self.xy[k:k + 1, 0], self.xy[k:k + 1, 1])[0])
            yaw_now = getattr(self, 'search_yaw', None)
            facing = yaw_now is None or abs(math.remainder(h - yaw_now, 2 * math.pi)) < math.radians(60)
            if lost_idx is not None and rad > 0.0 and facing:     # only if the car faces the route
                along = self.matcher.local_search(self.xy[k, 0], self.xy[k, 1], h, rs, as_,
                                                  radius=rad, yaw_range_deg=30.0)
                fa, fn = both(along), both(near)
                if math.hypot(along[1] - near[1], along[2] - near[2]) > 0.5 \
                        and fa >= fn - self.gp('route_prior_margin'):
                    self.get_logger().info(
                        f'relocalize: on the route at waypoint {k} ({fa * 100:.0f}%) rather '
                        f'than {math.hypot(along[1] - near[1], along[2] - near[2]):.1f} m '
                        f'off it ({fn * 100:.0f}%)')
                    near = along
        res = near
        inside = lambda c: limit is None or math.hypot(c[1] - limit[0], c[2] - limit[1]) <= limit[3]  # noqa: E731,E501
        if limit is not None and (res is None or not ok(res) or not inside(res)):
            # the car can only be near the trusted pose carried on by odom: search there only
            # (skipping the whole map took 12 s per try before, 2026-11-14)
            r6, a6 = self.rays(scan, 6)
            if trail is not None:
                r6, a6 = np.concatenate([r6, trail[0][::2]]), np.concatenate([a6, trail[1][::2]])
            wide = self.matcher.local_search(limit[0], limit[1], limit[2], r6, a6,
                                             radius=min(limit[3], 2.0))
            wide = max(wide, self.matcher.local_search(*wide[1:], rs, as_, radius=0.3,
                                                       yaw_range_deg=6), key=both)
            cands = [wide] + ([near] if near is not None and inside(near) else [])
            res = max(cands, key=both)
            if not ok(res):
                self.far_cuts += 1
                self.get_logger().info(
                    f'relocalize: nothing good within reach {limit[3]:.1f} m '
                    f'({self.matcher.fit(*res[1:], r, a) * 100:.0f}%), next try the whole map')
        elif res is None or not ok(res):
            # with the trail: the scan alone found the wrong place for a car nose-on to a wall.
            # 75 trail points cost ~25% (4.0 -> 5.1 s on right1047, idle Jetson, 2026-11-14)
            r6, a6 = self.rays(scan, 6)
            if trail is not None:
                r6, a6 = np.concatenate([r6, trail[0][::2]]), np.concatenate([a6, trail[1][::2]])
            res = None
            tol = self.gp('global_heading_tol_deg')
            if tol > 0.0:
                # the car points along the route almost always: 14 s -> ~3 s (2026-11-14,
                # the car stood 14 s on the track at the venue). Not found: everything
                yaw_now = getattr(self, 'search_yaw', None)
                if yaw_now is not None:
                    imu_tol = self.gp('imu_heading_tol_deg')
                    res = self.matcher.global_search(
                        r6, a6, heading_of=lambda xs, ys: np.full(len(xs), yaw_now), tol_deg=imu_tol)
                    self.get_logger().info(f'relocalize: whole map at the IMU heading '
                                           f'{math.degrees(yaw_now):.0f} +-{imu_tol:.0f} deg')
                else:
                    res = self.matcher.global_search(r6, a6, heading_of=self.route_heading,
                                                     tol_deg=tol)
                if self.matcher.fit(*res[1:], r, a) < self.gp('resume_fit'):
                    self.get_logger().info('relocalize: nothing along the route, full search')
                    res = None
            if res is None:
                res = self.matcher.global_search(r6, a6)
            # the global grid is coarse: polish around its answer with the denser scan
            res = max(res, self.matcher.local_search(*res[1:], rs, as_, radius=0.3,
                                                     yaw_range_deg=6), key=both)
            if near is not None and math.hypot(res[1] - near[1], res[2] - near[2]) > 0.5:
                # the far answer has to earn the jump
                far_fit, near_fit = both(res), both(near)
                if far_fit < near_fit + self.gp('global_min_gain'):
                    self.get_logger().info(
                        f'relocalize: kept the nearby pose ({near_fit * 100:.0f}%) over one '
                        f'{math.hypot(res[1] - near[1], res[2] - near[2]):.1f} m away '
                        f'({far_fit * 100:.0f}%)')
                    res = near
        fit = self.matcher.fit(*res[1:], r, a)
        if guess is not None:
            dyaw = math.atan2(math.sin(res[3] - guess[2]), math.cos(res[3] - guess[2]))
            self.get_logger().info(
                f'relocalize: {math.hypot(res[1] - guess[0], res[2] - guess[1]) * 100:.0f} cm '
                f'{math.degrees(dyaw):+.1f} deg from the estimate, fit {fit * 100:.0f}%')
        self.search_result = (fit,) + tuple(res[1:])

    def route_heading(self, xs, ys):
        """Driving direction of the nearest route point for map points [rad]."""
        _, i = self.route_tree.query(np.column_stack([xs, ys]))
        t = self.xy[(i + 1) % len(self.xy)] - self.xy[i - 1]
        return np.arctan2(t[:, 1], t[:, 0])

    def same_pose(self, a, b):
        """Two poses (x, y, yaw) are the same place for relocalization."""
        if a is None or b is None:
            return False
        dyaw = abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2])))
        return (math.hypot(a[0] - b[0], a[1] - b[1]) < self.gp('same_pose_dist')
                and math.degrees(dyaw) < self.gp('same_pose_yaw_deg'))

    def changed_area(self):
        """Still within changed_area_dist of where the pose was confirmed despite a low fit."""
        if self.quiet_from is None:
            return False
        odom = self.lookup('odom')
        if odom is None:
            return False
        if math.hypot(odom[0] - self.quiet_from[0], odom[1] - self.quiet_from[1]) < self.gp('changed_area_dist'):
            return True
        self.quiet_from = None
        return False

    def nudge_amcl(self, force=False):
        """Ask AMCL for an update without motion (at most every 0.1 s)."""
        now = time.monotonic()
        if (force or now - self.nudged_at > 0.1) and self.nomotion_cli.service_is_ready():
            self.nomotion_cli.call_async(Empty.Request())
            self.nudged_at = now

    def amcl_took_it(self, pose):
        """AMCL's pose is where the relocalization put it (carried on by odom since)."""
        if self.reloc_put is None or pose is None:
            return True
        put, odom_then = self.reloc_put
        return self.same_pose(self.carry_on(*put, odom_then), pose)

    def step_verify(self, pose):
        self.creep()
        self.nudge_amcl()
        now = time.monotonic()
        if now < self.verify_at or pose is None:
            return
        if not self.amcl_took_it(pose) and now < getattr(self, 'verify_until', 0.0):
            self.status = 'relocalized, waiting for AMCL to take the pose...'
            return
        fit = self.matcher.fit(*pose, *self.rays(self.scan, 3))
        if fit >= self.gp('resume_fit'):
            self.event(f'위치 재설정 완료 (맞음 {fit * 100:.0f}%) → 재출발')
            # the trail stays: if the car gets stuck again right away it must still be able to
            # back up. It is in the odom frame, so the pose correction does not affect it.
            self.recovered_at = self.lookup('odom')
            self.go()
        else:
            self.start_recovery(f'재설정 후에도 안 맞아요 ({fit * 100:.0f}%)')

    # ---------- main loop ----------
    def step(self):
        pose = self.lookup('map')
        self.pose_seen = pose
        if self.mode == 'reverse':
            return self.step_reverse()
        if self.mode == 'search':
            return self.step_search(pose)
        if self.mode == 'verify':
            return self.step_verify(pose)
        if self.mode == 'wait':
            return self.step_wait(pose)
        if pose is None:
            return self.stop('NO POSE (localization?)')
        x, y, yaw = pose
        i, err = self.nearest(x, y)
        self.err_seen = err
        if self.running and self.recovery_on:
            self.note_progress()
            self.apply_track(x, y, yaw)
            self.update_fit(x, y, yaw)
            v_now = max(self.speed_cmd, self.odom_v or 0.0)
            dynamic = (v_now > self.gp('lost_speed')
                       or (self.imu is not None and abs(self.imu[2]) > self.gp('lost_yaw_rate')))
            if dynamic and err < 0.5 * self.gp('off_path_limit'):
                self.low_since = None        # judge the fit again from when the car is calm
            if self.changed_area():
                self.low_since = None
            if self.low_since and time.monotonic() - self.low_since > self.gp('lost_time'):
                return self.start_recovery(f'맵과 {self.fit * 100:.0f}%만 맞음')
            # hit detection only exists to back out of a hit; with reversing off the car drives
            # exactly as before it was added (AEB and BLOCKED still stop it)
            if self.wrong_way(i, yaw):
                return self.start_recovery('경로와 반대 방향으로 달림')
            hit = self.hit_reason(x, y, yaw) if self.gp('reverse_enabled') else None
            if hit:
                return self.start_recovery(hit, hit=True)
        returning = (self.running and err > self.gp('off_path_limit') and self.fit is not None
                     and self.fit >= self.gp('return_fit') and err < 3 * self.gp('off_path_limit'))
        if self.running and err > self.gp('off_path_limit') and not returning:
            if self.recovery_on:
                return self.start_recovery(f'경로에서 {err:.2f} m 벗어남')
            self.running = False
            return self.stop(f'STOP off path {err:.2f} m')
        if self.running and not self.closed and i >= len(self.xy) - 2:
            self.running = False
            return self.stop('goal reached')
        if not self.running and self.speed_cmd == 0.0:
            return self.stop(f'paused i {i}/{len(self.xy)} off-path {err:.2f} m')

        v_ref = max(self.preview_speed(i), self.min_speed)
        self.v_want = v_ref
        ld = self.ld_min + self.ld_gain * v_ref
        # read every cycle, so the panel can switch it while driving
        if self.avoid_on and self.gp('avoid_enabled'):
            self.v_plan = v_ref
            goal, here, line = self.choose_offset(i, x, y, yaw)
            now = time.monotonic()
            if goal is None and self.last_line is not None and now - self.blocked_since < 0.3:
                # a single blocked plan right beside the obstacle: keep the last line slowly
                # for a moment instead of braking (AEB below still guards the arc)
                goal, here, line = self.offset, self.offset, self.last_line
                v_ref = self.min_speed
            elif goal is None:
                # nothing free: trail the obstacle on the current line; stuck too long: follow
                # the gap. Running stays on, the car goes round as soon as a shift is free.
                self.last_line = None
                self.publish_avoid(None)
                return self.trail_or_escape(i, x, y, yaw, v_ref, now)
            else:
                self.last_line, self.blocked_since = line, now
                self.trail_stop_since, self.ftg_until = None, 0.0
            # move the shift along with the distance driven
            span = self.cur_slope * max(self.speed_cmd, self.min_speed) * self.dt
            self.offset += max(-span, min(span, here - self.offset))
            if self.gp('avoid_speed') > 0.0 and (abs(self.offset) > 0.05 or abs(here) > 0.05):
                v_ref = min(v_ref, max(self.gp('avoid_speed'), self.min_speed))
            self.publish_avoid(line if abs(self.offset) > 0.01 or abs(here) > 0.01 else None)
        else:
            idx, _ = self.ahead(i, ld + 1.0)
            line = self.xy[idx]
        # first point of the (possibly shifted) line at least the lookahead away
        d = np.hypot(line[:, 0] - x, line[:, 1] - y)
        k = int(np.argmax(d >= ld)) if (d >= ld).any() else len(line) - 1
        tx, ty = line[k]
        steer = self.clamp_steer(self.pursuit_steer(x, y, yaw, tx, ty))

        zone = self.zone[i] if self.running else ''
        v = self.ramp(v_ref if self.running else 0.0, zone, steer)
        cap = self.turn_speed(steer, zone)
        if returning:
            cap = min(cap, self.gp('return_speed'))
        # what set the speed, for the log: following the CSV, still speeding up or slowing down
        state = 'accel' if v < v_ref - 1e-6 else 'decel' if v > v_ref + 1e-6 else 'csv'
        self.v_limit = state + (f':{zone}' if zone else '')
        if v > cap:
            v = max(cap, self.min_speed)     # straight away: the motor brakes to it
            self.v_limit = 'return' if returning and cap <= self.gp('return_speed') else 'turn'
        # reach from the command about to be sent (with its steering floor): while slowing down
        # for a corner that is more than the target speed. From standstill the ramp jumps to
        # min_speed, so a stopped car keeps a real stopping distance and does not creep
        hit = self.arc_obstacle(steer, self.aeb_reach(self.floor(v, steer) if v > 0 else 0.0))
        if hit is not None:
            return self.aeb_stop(steer, hit, x, y, yaw)

        self.aeb_clear(now=time.monotonic())
        if self.backoffs and self.backoff_at is not None:
            odom = self.lookup('odom')
            if odom and math.hypot(odom[0] - self.backoff_at[0], odom[1] - self.backoff_at[1]) > 0.5:
                self.backoffs, self.backoff_at = 0, None    # got away: back-offs start over
        self.speed_cmd = v
        if v > 0.0:
            # the ramp state stays as is; only the command gets the steering-dependent floor
            v = self.floor(v, steer)
            self.record_trail()
        mode = ('return' if returning else 'run') if self.running else 'stopping'
        extra = f' off {self.offset:+.2f}' if abs(self.offset) > 0.01 else ''
        fit = f' fit {self.fit * 100:.0f}%' if self.fit is not None else ''
        fit += f' fix {self.corrections}' if self.corrections else ''
        self.status = f'{mode} v {v:.2f} st {steer:+.2f} i {i}{extra}{fit}'
        self.drive(v, steer)
        self.publish_target(tx, ty)

    def publish_target(self, tx, ty):
        m = Marker()
        m.header.frame_id = 'map'
        m.type = Marker.SPHERE
        m.pose.position.x, m.pose.position.y = float(tx), float(ty)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.15
        m.color.g, m.color.a = 1.0, 1.0
        self.target_pub.publish(m)

    def publish_avoid(self, line):
        msg = Path()
        msg.header.frame_id = 'map'
        if line is not None:
            for x, y in line:
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
        self.avoid_pub.publish(msg)


def main():
    rclpy.init()
    node = PurePursuit()
    tty_ok = sys.stdin.isatty()
    old = termios.tcgetattr(sys.stdin) if tty_ok else None
    if tty_ok:
        tty.setcbreak(sys.stdin.fileno())
    print(__doc__)
    last_print = 0.0
    try:
        while rclpy.ok():
            try:
                rclpy.spin_once(node, timeout_sec=0.01)
            except Exception:
                if not rclpy.ok():   # a callback hit the context a signal just shut down
                    break
                raise
            if tty_ok and select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1)
                if k in ('\n', '\r'):
                    node.attempts = 0
                    node.go()
                elif k == ' ':
                    node.running = False
                    node.mode = 'drive'
                elif k == 'q':
                    break
            now = time.monotonic()
            if now - last_print > 0.1:
                # short enough not to wrap in a narrow terminal
                print(f'\r{node.status[:48]:<48}', end='', flush=True)
                last_print = now
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.run_log.close()
        try:
            node.drive(0.0, 0.0)
        except Exception:  # context already shut down by a signal
            pass
        if tty_ok:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.try_shutdown()
        print('\nstopped')


if __name__ == '__main__':
    main()
