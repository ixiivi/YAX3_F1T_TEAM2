#!/usr/bin/env python3
"""F1TENTH control panel: start/stop the stack, save maps, edit waypoints, drive.

Run with ~/MAGP/MAGP/panel.sh (sources ROS). Every program runs as a child process; its
output goes to a log tab and to logs/latest/<program>.log. Manual driving and E-STOP publish on /teleop (mux priority 100),
so they override autonomous /drive commands at any time.
"""
import glob
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from vesc_msgs.msg import VescStateStamped

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keyboard_teleop as kt  # noqa: E402  (speed steps / ramps shared with the terminal teleop)
from waypoint_nav import route_plan  # noqa: E402
from waypoint_nav.car_limits import PLAN_SHARE, car_limits_file, load_car_limits, save_car_limit  # noqa: E402

WS = os.path.expanduser('~/MAGP/MAGP')
MAPS = os.path.join(WS, 'maps')
WPS = os.path.join(WS, 'waypoints')
# SLAM drives are recorded here (bags/slam_<time>/seg_NN, one segment per 맵 저장) when the
# IEEE ieee_aslam package is installed: its Cartographer map is built from them after each save
BAGS = os.path.join(WS, 'bags')
BAG_TOPICS = '/scan /odom /tf /tf_static /sensors/imu/raw /sensors/core'
LOGS = os.path.join(WS, 'logs')
LOG_DIR = os.path.join(LOGS, time.strftime('%Y%m%d_%H%M%S'))  # this panel's copies of the log tabs
LOG_FILE_MAX = 50_000_000   # [characters] per log file
SETUP =f'source /opt/ros/humble/setup.bash && source {WS}/install/setup.bash'
SLAM_PARAMS = f'{WS}/src/f1tenth_system/f1tenth_stack/config/f1tenth_online_async.yaml'
LOG_LINES = 9
FONT_SCALE = 0.63    # the desktop text scale is 2x, which is too large for a third of a screen
DRIVE_ROW_H = 48     # [px] height of the keyboard / gamepad / E-STOP row
DRIVE_ICON_W = 56    # [px] width of the keyboard and gamepad buttons
TAB_FONT_SCALE = 0.85   # log tab titles, a little smaller than the rest of the panel
STATUS_CARD = 'padding:2px 6px; border-radius:4px; color:white;'
DOT_OFF = '#9e9e9e'
REMOTE_PID = '/tmp/f1t_panel_server.pid'   # written by panel_server.py while the Mac panel drives
HANDOFF = '/tmp/f1t_panel_handoff.json'    # running programs passed between this panel and the server
ESTOP_REQ = '/tmp/f1t_panel_estop_request'  # E-STOP pressed here while inactive: 'on' / 'off' for the server
ESTOP_STATE = '/tmp/f1t_panel_estop_state'  # the server's E-STOP, shown here while inactive
TAKEOVER_REQ = '/tmp/f1t_panel_takeover_request'  # "제어 가져오기": the server disconnects the Mac and hands over
PAD_REQ = '/tmp/f1t_panel_pad_command'      # pad command (RB + button x3) the server read while this panel drives
ERPM_GAIN = 4353.0   # speed_to_erpm_gain in vesc.yaml
REST_CURRENT = 1.0   # [A] above this the voltage sags, so the charge estimate is held
# resting LiPo voltage per cell -> state of charge [%]
LIPO_SOC = [(3.27, 0), (3.61, 5), (3.69, 10), (3.71, 15), (3.73, 20), (3.75, 25), (3.77, 30),
            (3.79, 35), (3.80, 40), (3.82, 45), (3.84, 50), (3.85, 55), (3.87, 60), (3.91, 65),
            (3.95, 70), (3.98, 75), (4.02, 80), (4.08, 85), (4.11, 90), (4.15, 95), (4.20, 100)]
# 위치 추정 / 주행 제어 choices: (key, combo text, short name for the event line, package or None).
# MAGP's own (the first) is selected every time the panel starts; an IEEE 2027 one is greyed
# out (tooltip: 준비 중) until its package is built and sourced (checked once at start)
LOC_ALGOS = [('amcl', 'AMCL (MAGP)', 'AMCL', None),
             # key stays 'aslam': the package is ieee_aslam (Cartographer pure localization)
             ('aslam', 'Cartographer (IEEE)', 'Cartographer', 'ieee_aslam')]
DRIVE_ALGOS = [('pure_pursuit', 'Pure Pursuit (MAGP)', 'Pure Pursuit', None),
               ('mppi', 'MPPI (IEEE)', 'MPPI', 'ieee_mppi')]
# those choices as buttons joined side by side (Panel._segmented): the outer corners rounded,
# the chosen one blue, the others grey. Disabled + chosen = locked while its program runs
SEGMENT_STYLE = (
    'QPushButton { border: 1px solid #9e9e9e; border-radius: 0; background: #e0e0e0;'
    ' color: #8a8a8a; padding: 3px 8px; }'
    'QPushButton#segFirst { border-top-left-radius: 5px; border-bottom-left-radius: 5px; }'
    'QPushButton#segMid, QPushButton#segLast { border-left: none; }'
    'QPushButton#segLast { border-top-right-radius: 5px; border-bottom-right-radius: 5px; }'
    'QPushButton:hover:enabled:!checked { background: #eceff1; color: #424242; }'
    'QPushButton:checked { background: #1565c0; border-color: #1565c0; color: white;'
    ' font-weight: bold; }'
    'QPushButton:checked:disabled { background: #6f93bf; border-color: #6f93bf; }'
    'QPushButton:disabled:!checked { color: #bdbdbd; }')


def map_label(path):
    return os.path.basename(path)[:-5] if path else '없음'


def waypoint_problem(map_name, wp_path):
    """Why this waypoint file cannot be driven on this map, or None. Waypoint files are named
    <map>_<anything>.csv; a route from another map can still lie mostly inside this one, so
    pure_pursuit's own check on the map area does not catch it."""
    if not wp_path:
        return f'{map_name} 맵의 웨이포인트 파일이 없어요. "웨이포인트 편집"으로 만드세요.'
    name = os.path.basename(wp_path)
    if not name.startswith(f'{map_name}_'):
        return (f'{name} 은(는) {map_name} 맵의 웨이포인트가 아니에요.\n'
                f'{map_name}_wp.csv 를 고르거나 "웨이포인트 편집"으로 만드세요.')
    try:
        with open(wp_path) as f:
            points = sum(1 for line in f if line.strip()) - 1  # without the header
    except OSError as e:
        return f'{name} 을(를) 읽지 못했어요: {e}'
    if points < 2:
        return f'{name} 이(가) 비어 있어요. "웨이포인트 편집"으로 다시 만드세요.'
    return None


def ros_package_installed(name):
    """The ROS package is built and sourced (same lookup as ros2 pkg prefix)."""
    try:
        get_package_prefix(name)
        return True
    except PackageNotFoundError:
        return False


def remote_server_running():
    """panel_server.py (the Mac panel's server) is up: it owns /teleop and the programs."""
    try:
        with open(REMOTE_PID) as f:
            os.kill(int(f.read()), 0)
        return True
    except (OSError, ValueError):
        return False


def group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except OSError:
        return False


def read_handoff():
    """Programs panel_server.py left running when the Mac disconnected, or None."""
    try:
        with open(HANDOFF) as f:
            h = json.load(f)
    except (OSError, ValueError):
        return None
    if h.get('from') != 'server':
        return None
    try:
        os.remove(HANDOFF)
    except OSError:
        pass
    return h


def map_files(map_yaml):
    """Files to move when a map is deleted: (map files, its waypoint files). A map whose name
    starts with this one keeps its own: deleting 1108 leaves 1108실험실.* and 1108_x_wp.csv."""
    stem = os.path.basename(map_yaml)[:-5]
    mine = sorted(p for p in glob.glob(f'{MAPS}/*') if os.path.isfile(p) and (
        os.path.basename(p).startswith(stem + '.') or os.path.basename(p) == f'{stem}_orig.pgm'))
    # its Cartographer map (IEEE ieee_aslam): maps/carto/<stem>.yaml and .pbstream
    mine += [p for p in (f'{MAPS}/carto/{stem}.yaml', f'{MAPS}/carto/{stem}.pbstream')
             if os.path.isfile(p)]
    stems = [os.path.basename(y)[:-5] for y in glob.glob(f'{MAPS}/*.yaml')]
    wps = []
    for p in sorted(glob.glob(f'{WPS}/{glob.escape(stem)}_*')):
        name = os.path.basename(p)
        if max((m for m in stems if name.startswith(m + '_')), key=len, default=None) == stem:
            wps.append(p)
    return mine, wps


def battery_percent(volts, cells):
    """Estimated charge [%] from the resting pack voltage."""
    cell = volts / cells
    if cell <= LIPO_SOC[0][0]:
        return 0.0
    for (v0, p0), (v1, p1) in zip(LIPO_SOC, LIPO_SOC[1:]):
        if cell <= v1:
            return p0 + (p1 - p0) * (cell - v0) / (v1 - v0)
    return 100.0


def log_lines(pending, text):
    """Split program output into finished lines, as (lines, unfinished rest). Terminal status
    updates that overwrite themselves with \\r are dropped: the run log CSV records them."""
    parts = (pending + text).split('\n')
    lines = []
    for part in parts[:-1]:
        line = part.rsplit('\r', 1)[-1]
        # a status line without a newline may sit right in front of a ROS log message
        m = re.search(r'\[(DEBUG|INFO|WARN|ERROR|FATAL)\]', line)
        lines.append(line[m.start():] if m else line)
    return lines, parts[-1].rsplit('\r', 1)[-1]


class LogFile:
    """Copy of one log tab under logs/<panel start time>/<key>.log, one timestamped line at a
    time. A disk problem turns the copy off; it never gets in the way of driving."""

    def __init__(self, key):
        self.path = os.path.join(LOG_DIR, f'{key}.log')
        self.f = None
        self.size = 0
        self.pending = ''
        self.off = False

    def _open(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        latest = os.path.join(LOGS, 'latest')
        if os.path.islink(latest) or not os.path.exists(latest):
            if os.path.islink(latest):
                os.remove(latest)
            os.symlink(os.path.basename(LOG_DIR), latest)
        self.f = open(self.path, 'a', encoding='utf-8', errors='replace')

    def write(self, text):
        lines, self.pending = log_lines(self.pending, text)
        self._put(lines)

    def note(self, text):
        self._put([text])

    def _put(self, lines):
        if self.off or not lines:
            return
        try:
            if self.f is None:
                self._open()
            stamp = time.strftime('%H:%M:%S')
            data = ''.join(f'{stamp} {line}\n' for line in lines)
            if self.size + len(data) > LOG_FILE_MAX:
                data = f'{stamp} [log file full, stopped copying here]\n'
                self.off = True
            self.f.write(data)
            self.f.flush()
            self.size += len(data)
        except OSError:
            self.off = True


class Proc(QtCore.QObject):
    """One child program in its own process group, output streamed to a log widget."""
    changed = QtCore.pyqtSignal()

    def __init__(self, name, log, key):
        super().__init__()
        self.name, self.log = name, log
        self.file = LogFile(key)
        self.p = None
        self.adopted = None   # process group panel_server.py started and handed over
        self.stopping = False  # SIGINT sent, not exited yet: its button shows "(끄는 중)"
        self.out = None       # its output file, handed back so the server can keep showing it

    def own(self):
        return self.p is not None and self.p.state() != QtCore.QProcess.NotRunning

    def running(self):
        if self.own():
            return True
        if self.adopted is not None and not group_alive(self.adopted):
            self.adopted = None
        return self.adopted is not None

    def pgid(self):
        if self.own():
            return int(self.p.processId())   # setsid: the group id is the leader's pid
        return self.adopted if self.running() else None

    def adopt(self, pgid, out=None):
        if not self.running() and group_alive(pgid):
            self.adopted, self.out = pgid, out
            self.log.appendPlainText(f'[맥 제어판에서 켠 {self.name} 넘겨받음, pgid {pgid}. '
                                     '로그는 서버 쪽에 있어요]\n')

    def start(self, cmd):
        if self.running():
            return
        self.adopted = self.out = None
        self.stopping = False
        self.p = QtCore.QProcess(self)
        self.p.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert('PYTHONUNBUFFERED', '1')
        env.insert('RCUTILS_COLORIZED_OUTPUT', '0')
        self.p.setProcessEnvironment(env)
        self.p.readyReadStandardOutput.connect(self._read)
        self.p.finished.connect(self._finished)
        self.log.appendPlainText(f'$ {cmd}\n')
        self.file.note(f'$ {cmd}')
        # setsid: own process group, so stop() reaches every node a launch file started
        self.p.start('setsid', ['bash', '-c', f'{SETUP} && exec {cmd}'])
        self.changed.emit()

    def stop(self):
        pid = self.pgid()
        if pid is None:
            return
        self.stopping = True
        self.changed.emit()
        try:
            os.killpg(pid, signal.SIGINT)   # like Ctrl+C: launch shuts its nodes down cleanly
        except ProcessLookupError:
            return
        # escalate if it does not exit
        QtCore.QTimer.singleShot(8000, lambda: self._kill(pid, signal.SIGTERM))
        QtCore.QTimer.singleShot(12000, lambda: self._kill(pid, signal.SIGKILL))

    def _kill(self, pid, sig):
        if self.pgid() == pid:
            try:
                os.killpg(pid, sig)
            except ProcessLookupError:
                pass

    def _read(self):
        text = bytes(self.p.readAllStandardOutput()).decode(errors='replace')
        self.file.write(text)
        self.log.moveCursor(QtGui.QTextCursor.End)
        self.log.insertPlainText(text)
        self.log.moveCursor(QtGui.QTextCursor.End)

    def _finished(self, code, _status):
        self.stopping = False
        self.log.appendPlainText(f'\n[{self.name} exited, code {code}]\n')
        self.file.note(f'[{self.name} exited, code {code}]')
        self.changed.emit()


class RosLink:
    """Status subscriptions plus the /teleop and pure pursuit command publishers."""

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('control_panel')
        self.core = None
        self.core_t = 0.0
        self.scan_times = []
        self.pp_status = ''
        self.pp_status_t = 0.0
        self.joy_t = 0.0
        self.events = []
        n = self.node
        n.create_subscription(VescStateStamped, '/sensors/core', self._core, 10)
        n.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)
        n.create_subscription(Joy, '/joy', self._joy, 10)
        n.create_subscription(String, '/pure_pursuit/status', self._pp, 10)
        n.create_subscription(String, '/pure_pursuit/event', lambda m: self.events.append(m.data), 10)
        self.teleop_pub = n.create_publisher(AckermannDriveStamped, '/teleop', 10)
        self.pp_cmd_pub = n.create_publisher(String, '/pure_pursuit/command', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, n)
        # callbacks run in a background thread; they only store plain values the GUI reads
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(n)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def _core(self, m):
        self.core, self.core_t = m.state, time.monotonic()

    def _scan(self, _m):
        now = time.monotonic()
        self.scan_times = [t for t in self.scan_times if now - t < 1.0] + [now]

    def _pp(self, m):
        self.pp_status, self.pp_status_t = m.data, time.monotonic()

    def _joy(self, _m):
        self.joy_t = time.monotonic()

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        age = (self.node.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        if age > 1.0:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def teleop(self, speed, steer):
        m = AckermannDriveStamped()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.drive.speed, m.drive.steering_angle = float(speed), float(steer)
        self.teleop_pub.publish(m)

    def pp(self, cmd):
        self.pp_cmd_pub.publish(String(data=cmd))


def emoji_pixmap(emoji, size=128):
    """The emoji drawn large and cropped to its visible pixels, for a centred button icon."""
    pm = QtGui.QPixmap(size * 2, size * 2)
    pm.fill(QtCore.Qt.transparent)
    p = QtGui.QPainter(pm)
    f = QtGui.QFont('Noto Color Emoji')
    f.setPixelSize(size)
    p.setFont(f)
    p.drawText(pm.rect(), QtCore.Qt.AlignCenter, emoji)
    p.end()
    img = pm.toImage()
    xs, ys = [], []
    for y in range(0, img.height(), 2):
        for x in range(0, img.width(), 2):
            if img.pixelColor(x, y).alpha() > 20:
                xs.append(x)
                ys.append(y)
    if not xs:
        return pm
    return pm.copy(QtCore.QRect(QtCore.QPoint(min(xs), min(ys)), QtCore.QPoint(max(xs) + 1, max(ys) + 1)))


class TitleDot(QtCore.QObject):
    """Small circle right after a group box title. The title's place depends on the style, so ask
    the style again whenever the box is shown or resized."""
    SIZE = 10

    def __init__(self, box):
        super().__init__(box)
        self.box = box
        self.dot = QtWidgets.QLabel(box)
        self.dot.setFixedSize(self.SIZE, self.SIZE)
        box.installEventFilter(self)

    def set_color(self, color):
        self.dot.setStyleSheet(f'background:{color}; border-radius:{self.SIZE // 2}px')

    def place(self):
        opt = QtWidgets.QStyleOptionGroupBox()
        self.box.initStyleOption(opt)
        r = self.box.style().subControlRect(QtWidgets.QStyle.CC_GroupBox, opt,
                                            QtWidgets.QStyle.SC_GroupBoxLabel, self.box)
        self.dot.move(r.right() + 6, r.center().y() - self.SIZE // 2 + 1)
        self.dot.raise_()

    def eventFilter(self, obj, ev):
        if ev.type() in (QtCore.QEvent.Resize, QtCore.QEvent.Show):
            self.place()
        return False


def fixed_font():
    f = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
    f.setPointSizeF(f.pointSizeF() * FONT_SCALE)
    return f


def nofocus(w):
    # buttons must not take keyboard focus, otherwise space/WASD would press them
    w.setFocusPolicy(QtCore.Qt.NoFocus)
    return w


class Panel(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('F1TENTH 제어판')
        self.setFocusPolicy(QtCore.Qt.StrongFocus)   # receives WASD when nothing else has focus
        self.ros = RosLink()
        self.manual = False
        self.loc_map = None        # map the running localization was started with
        self.pp_setup = (None, None)  # map and waypoints the running autonomy was started with
        self.estop = False
        self.target = self.speed = self.steer = 0.0
        self.last_t = self.stopped_at = time.monotonic()
        self.joy_live = False      # gamepad on and /joy arriving
        self.brake_until = 0.0     # keep braking this long after the gamepad is turned off
        self.rest_v = None         # smoothed pack voltage at low current, for the charge estimate
        self.remote = False        # panel_server.py runs: this window only shows status and logs
        self.estop_req_t = 0.0     # when E-STOP was last pressed here while inactive
        self.passthrough = {}      # server programs this panel has no tab for (pad reader): handed back as is

        self.tabs = nofocus(QtWidgets.QTabWidget())
        f = self.tabs.tabBar().font()
        f.setPointSizeF(f.pointSizeF() * TAB_FONT_SCALE)
        self.tabs.tabBar().setFont(f)
        self.procs = {}
        # short tab names, so all the log tabs fit beside each other, in the order they are used.
        # 맵·위치 shows 맵 저장 (right after SLAM) and 위치 찾기 (after AMCL)
        for key, label in [('bringup', 'Driver'), ('slam', 'SLAM'), ('localize', 'AMCL'),
                           ('tool', '맵·위치'), ('carto', 'Carto'), ('rviz', 'RViz'), ('map_editor', '맵 편집'),
                           ('editor', '웨이포인트'), ('pp', '자율주행'), ('joy', '조이스틱'),
                           ('straight', '직선')]:
            log = QtWidgets.QPlainTextEdit(readOnly=True)
            log.setMaximumBlockCount(3000)
            log.setFont(fixed_font())
            log.setMinimumHeight(QtGui.QFontMetrics(fixed_font()).lineSpacing() * LOG_LINES + 8)
            nofocus(log)
            self.tabs.addTab(log, label)
            pr = Proc(label, log, key)
            pr.changed.connect(self.refresh)
            self.procs[key] = pr
        # the SLAM drive's recording for the Cartographer map (no tab; its log file is kept)
        self.carto_ok = ros_package_installed('ieee_aslam')
        bag_log = QtWidgets.QPlainTextEdit(readOnly=True)
        bag_log.setMaximumBlockCount(500)
        self.procs['bag'] = Proc('녹화', bag_log, 'bag')
        self.procs['bag'].changed.connect(self.refresh)
        self.bag_session, self.bag_segs = None, []   # this SLAM run's folder and its segments
        self.bag_more = False         # start the next segment once the current one has closed
        self.carto_pending = None     # (map name, segments): build once the map is saved
        self.carto_rec_map = None     # map name while "Carto 맵: 주행 녹화" records
        self.straight_bag = None      # 직선 가감속 테스트: its recording,
        self.straight_stage = None    # and where it is: record, drive, closing, analyse

        lay = QtWidgets.QVBoxLayout(self)
        lay.addLayout(self._status_row())
        controls = QtWidgets.QWidget()
        rows = QtWidgets.QVBoxLayout(controls)
        rows.setContentsMargins(0, 0, 0, 0)
        top = QtWidgets.QHBoxLayout()
        left = QtWidgets.QVBoxLayout()
        left.addWidget(self._run_box())
        left.addWidget(self._map_box())
        left.addStretch(1)
        top.addLayout(left)
        top.addWidget(self._auto_box())
        rows.addLayout(top)
        for box in controls.findChildren(QtWidgets.QGroupBox):
            box.layout().setContentsMargins(6, 5, 6, 5)
            box.layout().setSpacing(3)
        # on a small screen the controls scroll; E-STOP stays outside so it is always visible
        self.scroll = nofocus(QtWidgets.QScrollArea(widgetResizable=True))
        self.scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.scroll.setWidget(controls)
        lay.addWidget(self.scroll)
        lay.addLayout(self._drive_row())
        lay.addWidget(self.tabs, 1)

        QtWidgets.QApplication.instance().installEventFilter(self)
        self.timer = QtCore.QTimer(self, interval=50, timeout=self.tick)   # 20 Hz
        self.timer.start()
        self.slow = QtCore.QTimer(self, interval=300, timeout=self.refresh_status)
        self.slow.start()
        self.reload_lists()
        self.refresh()

    # ---------- layout ----------
    def _status_row(self):
        # the name sits above each card and the card holds only the value, to keep the row narrow
        row = self.status = QtWidgets.QGridLayout()
        row.setHorizontalSpacing(4)
        row.setVerticalSpacing(1)
        self.st = {}
        for c, (k, name) in enumerate((('battery', '배터리'), ('vesc', 'VESC'), ('lidar', '라이다'),
                                       ('pose', '위치'), ('speed', '속도 (m/s)'))):
            if k != 'battery':   # its name shares a row with the cell count below
                row.addWidget(QtWidgets.QLabel(name), 0, c)
            lb = QtWidgets.QLabel('-', alignment=QtCore.Qt.AlignCenter)
            lb.setStyleSheet(f'{STATUS_CARD} background:#444')
            # always two lines tall, so the row does not jump when values with two lines appear
            lb.setText('0°\n약 0%')   # Hangul and symbols: their fallback fonts have taller lines
            lb.ensurePolished()
            lb.setMinimumHeight(lb.sizeHint().height())
            lb.setText('-')
            row.addWidget(lb, 1, c)
            row.setColumnStretch(c, 1)
            self.st[k] = lb
        self.st['pose'].setToolTip('SLAM이나 위치 추정을 켜면 나와요')
        self.st['battery'].setToolTip('잔량은 선택한 셀 수의 LiPo 기준 전압으로 계산한 추정치예요. '
                                      '주행 중에는 전압이 처져서 값을 갱신하지 않아요.')
        self.settings = QtCore.QSettings('MAGP', 'control_panel')
        self.cells_cb = nofocus(QtWidgets.QComboBox())
        self.cells_cb.setToolTip('배터리 셀 수')
        self.cells_cb.addItem('3S', 3)
        self.cells_cb.addItem('4S', 4)
        self.cells_cb.setCurrentIndex(self.cells_cb.findData(self.settings.value('cells', 3, type=int)))
        self.cells_cb.currentIndexChanged.connect(
            lambda: self.settings.setValue('cells', self.cells_cb.currentData()))
        title = QtWidgets.QHBoxLayout()
        title.addWidget(QtWidgets.QLabel('배터리'))
        # never narrower than its text: squeezed by the column, '3S' was cut off
        self.cells_cb.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToContents)
        self.cells_cb.setMinimumWidth(self.cells_cb.sizeHint().width())
        title.addWidget(self.cells_cb)
        row.addLayout(title, 0, 0)
        return row

    def _button(self, text, slot, color=None):
        b = nofocus(QtWidgets.QPushButton(text))
        b.clicked.connect(slot)
        if color:
            b.setStyleSheet(f'background:{color}; color:white; font-weight:bold')
        return b

    def _combo(self):
        # size to a short name, so one long file name cannot widen the whole panel
        c = nofocus(QtWidgets.QComboBox())
        c.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        c.setMinimumContentsLength(5)
        return c

    def _run_box(self):
        box = QtWidgets.QGroupBox('실행')
        g = QtWidgets.QGridLayout(box)
        g.setVerticalSpacing(2)
        # the name sits in the button, green while running, 2x2 to save room
        self.run_btn, self.run_name = {}, {}
        for i, (key, label, tip) in enumerate([('bringup', 'Driver', '라이다 + VESC'),
                                               ('slam', 'SLAM', '맵 만들기'),
                                               ('localize', 'AMCL', '위치 추정'),
                                               ('rviz', 'RViz', '')]):
            b = self._button(label, lambda _=False, k=key: self.toggle(k))
            b.setToolTip(tip)
            self.run_btn[key], self.run_name[key] = b, label
            g.addWidget(b, i // 2, i % 2)
        return box

    def _map_box(self):
        box = QtWidgets.QGroupBox('맵')
        g = QtWidgets.QGridLayout(box)
        self.map_cb = self._combo()
        self.map_cb.currentIndexChanged.connect(self.map_changed)
        g.addWidget(self.map_cb, 0, 0)
        reload_btn = self._small_icon_button('\U0001f504', self.reload_lists, '새로고침')
        g.addWidget(reload_btn, 0, 1)
        # no red background: it must not look like E-STOP
        g.addWidget(self._small_icon_button('\U0001f5d1\ufe0f', self.delete_map,
                                            '선택한 맵 삭제 (휴지통 폴더로 옮겨요)'), 0, 2)
        self.map_name = QtWidgets.QLineEdit(placeholderText='저장 이름')
        self.map_name.setMinimumWidth(10)
        g.addWidget(self.map_name, 1, 0)
        self.save_btn = self._button('맵 저장', self.save_map)
        g.addWidget(self.save_btn, 1, 1, 1, 2)
        g.addWidget(self._button('웨이포인트 편집', self.edit_waypoints), 2, 0)
        self.map_edit_btn = self._button('맵 편집', self.edit_map)
        self.map_edit_btn.setToolTip('벽 지우기/그리기. 처음 저장할 때 원본을 <맵>_orig.pgm으로 보관해요.\n'
                                     '저장한 맵은 위치 추정을 다시 켜야 적용돼요.')
        g.addWidget(self.map_edit_btn, 2, 1, 1, 2)
        # Cartographer map (IEEE ieee_aslam) for a map made earlier; SLAM + 맵 저장 makes it anyway
        if self.carto_ok:
            self.carto_map_btn = self._button('Carto 맵: 맵 그림으로', self.carto_from_map)
            self.carto_map_btn.setToolTip(
                '선택한 맵의 Cartographer 맵을 차 없이 만들어요 (1~2분, Carto 탭).\n'
                '가상의 차가 웨이포인트를 따라 맵 그림 위를 달리며 라이다를 흉내 내요.\n'
                '맵 그림의 오차도 그대로 따라와요: 트랙에 갈 수 있으면 "주행 녹화"가 더 좋아요.')
            g.addWidget(self.carto_map_btn, 3, 0)
            self.carto_rec_btn = self._button('Carto 맵: 주행 녹화', self.toggle_carto_rec)
            self.carto_rec_btn.setToolTip(
                '위치 추정을 켠 채로 트랙을 천천히 1~2바퀴 도는 동안 녹화해요.\n'
                '한 번 더 누르면 녹화를 끝내고 그 맵의 Cartographer 맵을 만들어요 (Carto 탭).')
            g.addWidget(self.carto_rec_btn, 3, 1, 1, 2)
        g.setColumnStretch(0, 1)
        return box

    def _small_icon_button(self, emoji, slot, tip):
        b = self._button('', slot)
        size = self.fontMetrics().height()
        b.setIcon(QtGui.QIcon(emoji_pixmap(emoji)))
        b.setIconSize(QtCore.QSize(size, size))
        b.setToolTip(tip)
        return b

    def _auto_box(self):
        box = QtWidgets.QGroupBox('자율주행')
        # grey off, yellow starting, green ready (status arriving, whoever started it)
        self.pp_dot = TitleDot(box)
        self.pp_dot.set_color(DOT_OFF)
        g = QtWidgets.QGridLayout(box)
        self.wp_cb = self._combo()
        g.addWidget(QtWidgets.QLabel('웨이포인트'), 0, 0)
        g.addWidget(self.wp_cb, 0, 1, 1, 3)
        # a car limit (each run, pure_pursuit max_speed); also the route top speed the waypoint
        # editor plans with when opened from here
        vmax_label = QtWidgets.QLabel('차 최고 속도')
        g.addWidget(vmax_label, 1, 0)
        self.vmax = QtWidgets.QDoubleSpinBox(minimum=0.5, maximum=6.0, singleStep=0.1, value=1.0,
                                             suffix=' m/s')
        self.vmax.setToolTip('차 한계: 자율주행을 켤 때마다 적용돼요. 경로(CSV) 속도가 더 낮으면 경로가 정해요.\n'
                             '웨이포인트 편집기를 열 때 그 경로의 경로 최고 속도로도 넘어가요.\n'
                             '그래서 경로를 만든 뒤 여기만 올리면 빨라지지 않아요. 경로를 다시 저장하세요.')
        vmax_label.setToolTip(self.vmax.toolTip())
        g.addWidget(self.vmax, 1, 1, 1, 3)
        # button colours follow the pad: X blue 위치 찾기, A green 출발, Y yellow 정지, B red E-STOP
        self.reloc_btn = self._button('위치 찾기', self.relocalize, '#1565c0')
        self.reloc_btn.setToolTip('맵 전체에서 현재 위치를 다시 찾아요 (패드: RB + X 두 번)')
        g.addWidget(self.reloc_btn, 2, 0, 1, 2)
        self.pp_btn = self._button('자율주행 준비', lambda: self.toggle('pp'))
        g.addWidget(self.pp_btn, 2, 2, 1, 2)
        self.go_btn = self._button('출발', self.go, '#2e7d32')
        self.stop_btn = self._button('정지 (감속)', lambda: self.ros.pp('stop'), '#f9a825')
        g.addWidget(self.go_btn, 3, 0, 1, 2)
        g.addWidget(self.stop_btn, 3, 2, 1, 2)
        # driving options live in a settings popup (one gear button instead of a column of boxes)
        self.settings_dlg = self._settings_dialog()
        self.settings_btn = self._button('\u2699\ufe0f 주행 설정', self.settings_dlg.show)
        self.settings_btn.setToolTip('위치 추정 / 주행 제어 선택, 장애물 우회, 후진, 위치 찾는 동안 주행, '
                                     '위치 보정, AMCL 가볍게')
        g.addWidget(self.settings_btn, 4, 0, 1, 4)
        # the node's own status lines are in the 자율주행 log tab; here only the last event
        self.event_label = QtWidgets.QLabel('')
        self.event_label.setWordWrap(True)
        self.event_label.setStyleSheet('color:#e65100; font-weight:bold')
        g.addWidget(self.event_label, 5, 0, 1, 4)
        g.setRowStretch(6, 1)
        # connected last: algo_changed touches the settings popup, its button and the event line
        for grp in (self.loc_algo_grp, self.drive_algo_grp):
            grp.buttonToggled.connect(lambda _b, on: on and self.algo_changed())
        # the limit line follows the route, both sides' boxes, and a route the editor saved
        self.wp_cb.currentIndexChanged.connect(self.update_limit_label)
        # (not 'box': that name holds this group box, returned below)
        for spin in (self.vmax, self.accel_sb, self.alat_sb, self.decel_sb):
            spin.valueChanged.connect(self.update_limit_label)
        self.procs['editor'].changed.connect(self.update_limit_label)
        self.algo_changed()
        return box

    def update_limit_label(self, *_):
        """The table under the car limits in 주행 설정: with the chosen route, both sides of each
        limit and the one that actually holds the car back (경로 = route plan, 차 = car limit).
        The car follows the lower of the two."""
        wp = self.wp_cb.currentData()
        if not wp:
            self.limit_label.setText('실제로 걸리는 값: 웨이포인트를 고르면 나와요')
            return
        plan = route_plan.saved_plan(wp)
        mppi = self.drive_algo() == 'mppi'   # it is given only max_speed
        # (name, unit, route side or None when unknown, car side)
        rows = [('최고 속도', 'm/s', route_plan.route_top_speed(wp), self.vmax.value())]
        if not mppi:
            # pure_pursuit plans the route again at start with PLAN_SHARE of the car's speed-up /
            # slow-down (a route without a saved plan keeps its CSV speeds: unknown here)
            share = (lambda sb: PLAN_SHARE * sb.value()) if plan else (lambda sb: None)
            rows += [('가속', 'm/s²', share(self.accel_sb), self.accel_sb.value()),
                     ('감속', 'm/s²', share(self.decel_sb), self.decel_sb.value()),
                     ('코너 횡가속', 'm/s²', plan.get('alat'), self.alat_sb.value())]
        table = []
        for name, unit, route, car in rows:
            if route is None:
                value, side = car, '차'
            else:
                value, side = (route, '경로') if route < car - 1e-9 else (car, '차')
            table.append(f'<tr><td>{name}</td><td align=right>'
                         + ('?' if route is None else f'{route:.2f}')
                         + f'</td><td align=right>&nbsp;&nbsp;{car:.2f}</td>'
                         f'<td align=right>&nbsp;&nbsp;<b>{value:.2f}</b> {unit} ({side})</td></tr>')
        notes = []
        if mppi:
            notes.append('MPPI에는 최고 속도만 넘겨요.')
        elif not plan:
            notes.append('? = 이 경로는 경로 계획값 없이 저장됐어요 (CSV 속도 그대로 달려요). '
                         '편집기에서 다시 저장하면 나와요.')
        else:
            notes.append(f'경로 가속·감속 = 차 × {PLAN_SHARE:g}: 자율주행을 켤 때 경로 속도를 '
                         '이 값과 바닥 그립으로 다시 계산해요.')
        top = rows[0][2]
        if top is not None and self.vmax.value() > top + 1e-9:
            notes.append(f'차 최고 속도를 경로 최고 속도 {top:.2f}보다 올려도 빨라지지 않아요. '
                         '경로를 편집기에서 다시 저장하세요.')
        if self.procs['pp'].running():
            notes.append('켜져 있는 자율주행은 켤 때의 경로와 최고 속도를 계속 써요.')
        self.limit_label.setText(
            f'<b>실제로 걸리는 값</b> ({os.path.basename(wp)}, 경로·차 중 낮은 쪽)'
            '<table cellspacing=0 cellpadding=3><tr><th></th><th align=right>&nbsp;&nbsp;경로</th><th align=right>&nbsp;&nbsp;차</th>'
            '<th align=right>실제</th></tr>' + ''.join(table) + '</table>'
            + '<br>'.join(f'<span style="color:#757575">· {n}</span>' for n in notes))
        dlg = getattr(self, 'settings_dlg', None)   # not yet while the popup is being built
        if dlg is not None and dlg.isVisible():
            QtCore.QTimer.singleShot(0, dlg.adjustSize)   # fit the new table, no empty space

    def _segmented(self, choices):
        """위치 추정 / 주행 제어 choice: buttons joined side by side, the chosen one blue, the
        others grey, every button of a row equally wide. One whose package is not installed is
        greyed out and cannot be chosen; its tooltip says why. Returns (widget, QButtonGroup); each button carries its key in the 'algo' property."""
        box = QtWidgets.QWidget()
        box.setStyleSheet(SEGMENT_STYLE)
        row = QtWidgets.QHBoxLayout(box)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(0)
        grp = QtWidgets.QButtonGroup(box)   # exclusive: exactly one stays chosen
        for i, (key, text, _short, pkg) in enumerate(choices):
            ready = pkg is None or ros_package_installed(pkg)
            b = nofocus(QtWidgets.QPushButton(text))
            b.setCheckable(True)
            b.setProperty('algo', key)
            b.setObjectName('segFirst' if i == 0 else 'segLast' if i == len(choices) - 1 else 'segMid')
            b.setToolTip('켜져 있는 동안에는 바꿀 수 없어요' if ready else
                         f'준비 중: {pkg} 패키지가 아직 없어요. 빌드한 뒤 제어판을 다시 켜면 고를 수 있어요.')
            b.setEnabled(ready)
            grp.addButton(b, i)
            row.addWidget(b, 1)
        # all as wide as the widest name in bold (the chosen one is bold, or it is cut off):
        # with the same stretch the row splits 1:1 whatever the names' lengths
        bold = QtGui.QFont(grp.buttons()[0].font())
        bold.setBold(True)
        widest = max(QtGui.QFontMetrics(bold).horizontalAdvance(b.text()) for b in grp.buttons())
        for b in grp.buttons():
            b.setMinimumWidth(widest + 2 * 8 + 6)
        grp.button(0).setChecked(True)   # MAGP's own, every time the panel starts
        return box, grp

    def loc_algo(self):
        return self.loc_algo_grp.checkedButton().property('algo')

    def drive_algo(self):
        return self.drive_algo_grp.checkedButton().property('algo')

    def algo_summary(self):
        """The chosen pair as one short line, e.g. 'AMCL + MPPI'."""
        short = {key: s for key, _text, s, _pkg in LOC_ALGOS + DRIVE_ALGOS}
        return f'{short[self.loc_algo()]} + {short[self.drive_algo()]}'

    def algo_changed(self, *_):
        """Grey out the settings that the chosen programs do not have."""
        pp = self.drive_algo() == 'pure_pursuit'
        for w in self.pp_only_widgets:
            w.setEnabled(pp)
        self.search_drive_value()   # its speed box follows the check box
        amcl = self.loc_algo() == 'amcl'
        self.amcl_mode_label.setEnabled(amcl)
        self.amcl_mode_cb.setEnabled(amcl)
        # pure_pursuit's drift fix nudges AMCL; with Cartographer it is always off (start_proc):
        # its small /initialpose corrections restarted Cartographer and made the sim worse
        self.drift_cb.setEnabled(pp and amcl)
        if not hasattr(self, 'drift_tip'):
            self.drift_tip = self.drift_cb.toolTip()
        self.drift_cb.setToolTip(self.drift_tip if amcl else '위치 추정 = Cartographer일 때는 항상 꺼져요')
        self.event_label.setText(self.algo_summary())
        self.update_limit_label()

    def _drive_row(self):
        """Keyboard and gamepad as small square buttons (blue while on), E-STOP beside them.

        Outside the scroll area, so all three are always on screen."""
        row = QtWidgets.QHBoxLayout()
        self.estop_btn = self._button('긴급 정지', self.toggle_estop, '#c62828')
        self.estop_btn.setMinimumHeight(DRIVE_ROW_H)
        f = self.estop_btn.font()
        f.setPointSize(f.pointSize() + 3)
        self.estop_btn.setFont(f)
        self.manual_btn = self._icon_button('\u2328\ufe0f', self.toggle_manual,
                                            '키보드 조종 (켜면 자율주행보다 우선)\n'
                                            'W/S 속도 ±   A/D 조향   X 조향 중앙\n'
                                            'Space 감속 정지   B 즉시 정지\n'
                                            '키 한 번 = 한 단계, 꾹 눌러도 한 번')
        self.joy_btn = self._icon_button('\U0001f579\ufe0f', self.toggle_joy,
                                         '조이스틱 조종\n'
                                         'RB 누른 채 RT 가속, LT 후진, 왼쪽 스틱 조향\n'
                                         'LB 자율주행 허용   둘 다 놓으면 정지\n'
                                         '주황색: 켜져 있지만 패드 입력이 없어요 (연결·전원 확인)')
        # only while the Mac panel drives, where the Mac panel has its 연결 해제 button
        self.take_btn = self._icon_button('\U0001f4e5', self.request_takeover,
                                          '제어 가져오기: 맥 제어판 연결을 끊고 여기서 바로 이어받아요.\n'
                                          '켜져 있는 프로그램과 자율주행은 그대로 계속돼요.')
        self.take_btn.hide()
        row.addWidget(self.manual_btn)
        row.addWidget(self.joy_btn)
        row.addWidget(self.take_btn)
        row.addWidget(self.estop_btn, 1)
        return row

    def _icon_button(self, emoji, slot, tip):
        b = self._button('', slot)
        b.setFixedSize(DRIVE_ICON_W, DRIVE_ROW_H)
        # as text the emoji sits off centre (its glyph has uneven side bearings); as an icon cut to
        # the drawn pixels Qt centres it exactly
        b.setIcon(QtGui.QIcon(emoji_pixmap(emoji)))
        b.setIconSize(QtCore.QSize(DRIVE_ROW_H * 6 // 10, DRIVE_ROW_H * 6 // 10))
        b.setToolTip(tip)
        return b

    def place_rviz(self, tries=20):
        """Move RViz beside this window. It ignores -geometry, so find its window once it opens."""
        out = subprocess.run(['xwininfo', '-root', '-tree'],
                             capture_output=True, text=True, check=False).stdout
        found = re.search(r'(0x[0-9a-f]+) "[^"]*RViz[^"]*": \("rviz2"', out)
        if found:
            # wait for RViz to finish applying its saved window size
            QtCore.QTimer.singleShot(2000, lambda: self.move_rviz(int(found.group(1), 16)))
        elif tries > 0:
            QtCore.QTimer.singleShot(500, lambda: self.place_rviz(tries - 1))

    def move_rviz(self, window_id):
        """Fill the screen to the right of this window: two thirds, unless it was resized."""
        area = QtWidgets.QApplication.primaryScreen().availableGeometry()
        left = self.frameGeometry().right() + 1
        QtGui.QWindow.fromWinId(window_id).setGeometry(
            left, area.y(), area.right() + 1 - left, self.height())

    def fit_to_screen(self):
        """Fill the left third of the screen, leaving the other two thirds for RViz."""
        area = QtWidgets.QApplication.primaryScreen().availableGeometry()
        line = self.fontMetrics().height()
        self.resize(area.width() // 3, area.height() - 3 * line)   # title bar and frame
        self.move(area.topLeft())

    def resizeEvent(self, ev):
        # wrapped labels make the controls taller as the window narrows: take that height from
        # the logs, and only scroll once the logs are down to their minimum
        super().resizeEvent(ev)
        lay = self.layout()
        m = lay.contentsMargins()
        fixed = (m.top() + m.bottom() + 3 * lay.spacing() + self.status.sizeHint().height()
                 + self.estop_btn.minimumSizeHint().height() + self.tabs.minimumSizeHint().height())
        controls = self.scroll.widget().layout()
        need = controls.totalHeightForWidth(self.width() - m.left() - m.right())
        if need < 0:   # before the first layout pass
            need = controls.sizeHint().height()
        self.scroll.setMinimumHeight(min(need, max(self.height() - fixed,
                                                   4 * self.fontMetrics().height())))

    # ---------- actions ----------
    def selected_map(self):
        return self.map_cb.currentData()

    def reload_lists(self):
        cur_map, cur_wp = self.map_cb.currentData(), self.wp_cb.currentData()
        self.map_cb.blockSignals(True)
        self.map_cb.clear()
        for y in sorted(glob.glob(f'{MAPS}/*.yaml'), key=os.path.getmtime, reverse=True):
            self.map_cb.addItem(os.path.basename(y)[:-5], y)
        if cur_map and self.map_cb.findData(cur_map) >= 0:
            self.map_cb.setCurrentIndex(self.map_cb.findData(cur_map))
        self.map_cb.blockSignals(False)
        self.wp_cb.clear()
        for c in sorted(glob.glob(f'{WPS}/*.csv'), key=os.path.getmtime, reverse=True):
            self.wp_cb.addItem(os.path.basename(c), c)
        if cur_wp and self.wp_cb.findData(cur_wp) >= 0:
            self.wp_cb.setCurrentIndex(self.wp_cb.findData(cur_wp))
        else:
            self.map_changed()
        self.update_limit_label()   # the route may have been saved again with the same name

    def map_changed(self):
        # pick the waypoint file made for this map, if any
        m = self.map_cb.currentText()
        for i in range(self.wp_cb.count()):
            if self.wp_cb.itemText(i).startswith(m):
                self.wp_cb.setCurrentIndex(i)
                return

    def warn(self, text):
        QtWidgets.QMessageBox.warning(self, 'F1TENTH 제어판', text)

    def _settings_dialog(self):
        """Popup with the driving options. Autonomy options apply at once while it runs
        (ros2 param set); 'AMCL 가볍게' applies the next time 위치 추정 (AMCL) starts."""
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle('주행 설정')
        self.avoid_cb = QtWidgets.QCheckBox('장애물 우회', checked=True)
        self.avoid_cb.setToolTip('경로 위 장애물을 옆으로 비켜 가요. 끄면 AEB만 막아 줘요.')
        self.reverse_cb = QtWidgets.QCheckBox('벽에 박으면 후진', checked=True)
        self.reverse_cb.setToolTip('앞바퀴나 범퍼가 벽에 닿으면 지나온 길로 후진해요.\n'
                                   '끄면 충돌 감지도 꺼져요. 위치가 틀어지면 후진 없이 제자리에서 다시 잡아요.')
        self.search_drive_cb = QtWidgets.QCheckBox('위치 찾는 동안 계속 주행', checked=False)
        self.search_drive_cb.setToolTip('위치를 다시 찾는 동안 멈추지 않고 라이다로 본 가장 넓은 빈 곳 쪽으로\n'
                                        '천천히 굴러가요 (AEB는 그대로). 끄면 예전처럼 서서 찾아요.')
        self.search_speed = QtWidgets.QDoubleSpinBox(minimum=0.5, maximum=2.0, singleStep=0.1,
                                                     value=1.0, suffix=' m/s')
        self.search_speed.setToolTip('위치 찾는 동안 굴러가는 속도')
        self.drift_cb = QtWidgets.QCheckBox('주행 중 위치 보정 (drift fix)', checked=True)
        self.drift_cb.setToolTip('맵 일치도가 낮으면 근처를 스캔 매칭으로 찾아 AMCL을 바로잡아요.\n'
                                 '끄면 AMCL만 써요. 위치를 잃었을 때 다시 찾는 기능은 그대로예요.')
        # car limits: what the car can do, applied on top of the route plan (the CSV speeds the
        # waypoint editor computed with its own 경로 횡가속 / 경로 가속); the lower one wins
        # 2026-11-15 on the rubber floor: corners were limited by speed-up 26% of the time, the
        # steering cap only 2%; the VESC speed ramp (28000 ERPM/s) allows about 6 m/s^2
        # both come from car_limits.yaml (차 한계, shared with pure_pursuit, the editor and the Mac
        # panel) and are written back there when changed (car_limit_changed)
        car = load_car_limits()
        self.accel_sb = QtWidgets.QDoubleSpinBox(minimum=2.0, maximum=7.0, singleStep=0.25,
                                                 suffix=' m/s²')
        self.accel_sb.setValue(car['accel'])
        self.accel_sb.setToolTip('차 가속 한계. 경로 가속(웨이포인트 편집기)이 이보다 커도 여기서 잘려요 (최대 7.0).\n'
                                 '너무 높으면 출발할 때 바퀴가 헛돌아요.\n'
                                 '바꾸면 차 한계 파일(car_limits.yaml)에 저장돼서 맥 제어판, 다음 주행에도 같은 값이에요.')
        self.alat_sb = QtWidgets.QDoubleSpinBox(minimum=2.0, maximum=12.0, singleStep=0.25,
                                                suffix=' m/s²')
        self.alat_sb.setValue(car['steer_alat'])
        self.alat_sb.setToolTip('차 코너 한계 (실제 조향으로 본 횡가속). 경로 횡가속(웨이포인트 편집기, 경로 모양으로\n'
                                '계산)으로 정한 코너 속도가 이보다 빨라도 여기서 잘려요 (최대 12.0, 고무 바닥 기준).\n'
                                f'풀악셀 구간에서는 이 값 대신 boost_steer_alat ({car["boost_steer_alat"]:g})이 걸려요.\n'
                                '너무 높으면 코너에서 바깥으로 밀려요.\n'
                                '바꾸면 차 한계 파일(car_limits.yaml)에 저장돼서 맥 제어판, 다음 주행에도 같은 값이에요.')
        self.decel_sb = QtWidgets.QDoubleSpinBox(minimum=1.0, maximum=7.0, singleStep=0.25,
                                                 suffix=' m/s²')
        self.decel_sb.setValue(car['stop_decel'])
        self.decel_sb.setToolTip('차 감속 한계 (stop_decel): 주행 중 속도를 줄일 때 (경로의 감속, 앞 공간, 복귀 표시 뒤).\n'
                                 '경로 감속(웨이포인트 편집기)이 이보다 커도 여기서 잘려요.\n'
                                 '너무 높으면 바퀴가 잠겨서 오히려 덜 서요. 직선 가감속 테스트로 재요.\n'
                                 f'풀브레이크 구간에서는 이 값 대신 brake_decel ({car["brake_decel"]:g})이 걸려요.\n'
                                 '바꾸면 차 한계 파일(car_limits.yaml)에 저장돼서 맥 제어판, 다음 주행에도 같은 값이에요.')
        self.grip_sb = QtWidgets.QDoubleSpinBox(minimum=0.0, maximum=12.0, singleStep=0.25,
                                                suffix=' m/s²', specialValueText='끔')
        self.grip_sb.setValue(car['grip'])
        self.grip_sb.setToolTip('바닥 그립 (마찰원, grip): 타이어가 버티는 가속도, 옆·앞뒤 합쳐서.\n'
                                '경로 계획이 코너에서 이보다 큰 횡가속을 안 쓰고, 코너 안에서는 남은 그립만큼만\n'
                                '가감속해요. 끔 = 마찰원 없이 계획. "바닥 그립 측정"이 재서 넣어줘요.\n'
                                '경로 속도에 들어가는 값이라, 자율주행을 다시 켤 때 경로 속도를 다시 계산하며 반영돼요.')
        self.keep_cb = QtWidgets.QCheckBox('피할 때 속도 유지 (시험 중)', checked=False)
        self.keep_cb.setToolTip('빈 쪽으로 피할 때 1.2 m/s로 줄이지 않고 지금 속도를 유지해요.\n'
                                '시뮬에서는 더 느렸어요 (장애물에 더 빨리 다가가서 더 세게 다시 줄임).')
        self.gpu_cb = QtWidgets.QCheckBox('위치 탐색에 GPU 사용', checked=False)
        self.gpu_cb.setToolTip('위치를 다시 찾을 때 후보 위치 계산을 GPU로 해요 (CPU와 같은 결과, 3~4배 빠름).\n'
                               '자율주행 준비 / 위치 찾기를 다시 켤 때 적용돼요.')
        # AMCL load, applied the next time 위치 추정 (AMCL) starts: normal / light / ultra
        self.amcl_mode_cb = nofocus(QtWidgets.QComboBox())
        # data: (launch amcl mode, scan_every). Sim 2026-11-25: every 4th scan (5 Hz there) cut the
        # map fit 0.66 -> 0.42 with an idle CPU; use it only when the Jetson is really short of CPU
        for label, mode in (('기본 (입자 2000, 레이저 180, 2.5 cm마다)', ('normal', 1)),
                            ('가볍게 (입자 1000, 레이저 60, 20 cm마다)', ('light', 1)),
                            ('아주 가볍게 (가볍게 + 스캔 2번에 1번)', ('ultra', 2)),
                            ('아주아주 가볍게 (가볍게 + 스캔 4번에 1번)', ('ultra', 4))):
            self.amcl_mode_cb.addItem(label, mode)
        self.amcl_mode_cb.setCurrentIndex(1)
        self.amcl_mode_cb.setToolTip('AMCL 계산량. 아주 가볍게는 라이다 스캔 2번 / 4번에 1번만 AMCL에 넘겨요 (40 → 20 / 10 Hz).\n'
                                     '시뮬에서는 4번에 1번이 위치 정확도를 꽤 떨어뜨렸어요. CPU가 정말 모자랄 때만 쓰세요.\n'
                                     '자율주행과 AEB는 그대로 40 Hz를 써요. 위치 추정(AMCL)을 다시 켤 때 적용돼요.')
        self.amcl_mode_label = QtWidgets.QLabel('AMCL 계산량')
        self.amcl_mode_label.setToolTip('위치 추정 = AMCL일 때만 써요')
        accel_label = QtWidgets.QLabel('차 가속')
        accel_label.setToolTip(self.accel_sb.toolTip())
        alat_label = QtWidgets.QLabel('차 코너')
        alat_label.setToolTip(self.alat_sb.toolTip())
        decel_label = QtWidgets.QLabel('차 감속')
        decel_label.setToolTip(self.decel_sb.toolTip())
        grip_label = QtWidgets.QLabel('바닥 그립')
        grip_label.setToolTip(self.grip_sb.toolTip())
        self.limit_widgets = (decel_label, grip_label)   # placed in the settings popup
        # options of pure_pursuit itself: greyed out while 주행 제어 = MPPI (algo_changed).
        # search_speed follows search_drive_cb in search_drive_value
        self.pp_only_widgets = [self.avoid_cb, self.keep_cb, self.search_drive_cb,
                                accel_label, self.accel_sb, alat_label, self.alat_sb,
                                decel_label, self.decel_sb]
        for w in self.pp_only_widgets + [self.search_speed]:
            w.setToolTip('[Pure Pursuit 전용]\n' + w.toolTip())
        # MAGP's code or its IEEE 2027 replacement, at the top. Each is fixed while its program
        # runs (refresh); a click then explains why (eventFilter)
        self.loc_algo_box, self.loc_algo_grp = self._segmented(LOC_ALGOS)
        self.drive_algo_box, self.drive_algo_grp = self._segmented(DRIVE_ALGOS)
        # what actually holds the car back with the chosen route (update_limit_label)
        self.limit_label = QtWidgets.QLabel('')
        self.limit_label.setWordWrap(True)
        self.limit_label.setTextFormat(QtCore.Qt.RichText)

        def group(title):
            box = QtWidgets.QGroupBox(title)
            grid = QtWidgets.QGridLayout(box)
            grid.setColumnStretch(1, 1)
            return box, grid
        # grouped by what they do; each choice of program sits on top of its own options
        loc_box, lg = group('위치 추정')
        lg.addWidget(self.loc_algo_box, 0, 0, 1, 2)
        lg.addWidget(self.amcl_mode_label, 1, 0)
        lg.addWidget(self.amcl_mode_cb, 1, 1)
        lg.addWidget(self.drift_cb, 2, 0, 1, 2)
        lg.addWidget(self.search_drive_cb, 3, 0)
        lg.addWidget(self.search_speed, 3, 1)
        lg.addWidget(self.gpu_cb, 4, 0, 1, 2)
        drive_box, dg = group('주행 제어')
        dg.addWidget(self.drive_algo_box, 0, 0, 1, 2)
        dg.addWidget(self.avoid_cb, 1, 0, 1, 2)
        dg.addWidget(self.keep_cb, 2, 0, 1, 2)
        dg.addWidget(self.reverse_cb, 3, 0, 1, 2)
        speed_box, sg = group('속도 한계')
        speed_box.setToolTip('차 한계는 차가 낼 수 있는 값이에요 (car_limits.yaml, 맥 제어판도 같은 값).\n'
                             '경로 계획값은 웨이포인트 편집기에서 정하고 경로와 함께 저장돼요.\n'
                             '실제 주행은 둘 중 낮은 쪽을 따라요.\n'
                             f'차 한계 파일: {car_limits_file()}\n'
                             '여기 없는 값 (파일에서 고쳐요, 다시 켜면 적용): '
                             + ', '.join(f'{n} {car[n]:g}' for n in ('stop_decel', 'boost_accel',
                                                                      'brake_decel', 'boost_steer_alat')))
        sg.addWidget(accel_label, 0, 0)
        sg.addWidget(self.accel_sb, 0, 1)
        sg.addWidget(alat_label, 0, 2)
        sg.addWidget(self.alat_sb, 0, 3)
        decel_label, grip_label = self.limit_widgets
        sg.addWidget(decel_label, 1, 0)
        sg.addWidget(self.decel_sb, 1, 1)
        sg.addWidget(grip_label, 1, 2)
        sg.addWidget(self.grip_sb, 1, 3)
        sg.setColumnStretch(3, 1)
        sg.addWidget(self.limit_label, 2, 0, 1, 4)
        self.grip_btn = QtWidgets.QPushButton('바닥 그립 측정')
        self.grip_btn.setToolTip('오늘 주행 기록(runs/)에서 이 바닥의 타이어 한계 횡가속을 구해서\n'
                                 '차 코너 한계로 쓸 값을 추천해요. 조향을 더 꺾어도 더 안 도는 지점을 찾아요\n'
                                 '(바퀴 속도 x IMU 회전 속도). 코너를 미끄러질 만큼 빠르게 돈 기록이 있어야 해요.')
        self.grip_btn.clicked.connect(self.measure_grip)
        sg.addWidget(self.grip_btn, 3, 0, 1, 2)
        self.pp_only_widgets.append(self.grip_btn)
        self.straight_btn = QtWidgets.QPushButton('직선 가감속 테스트')
        self.straight_btn.setToolTip('차가 스스로 직선으로 목표 속도까지 가속한 뒤 제동해서 멈춰요 (녹화).\n'
                                     '끝나면 라이다 기준으로 실제 가속/감속과 바퀴 미끄러짐을 분석해요.\n'
                                     '드라이버만 켜고 자율주행은 끈 채로, 앞에 벽이 있는 긴 직선에서.')
        self.straight_btn.clicked.connect(self.straight_test)
        sg.addWidget(self.straight_btn, 3, 2, 1, 2)
        lay = QtWidgets.QVBoxLayout(dlg)
        for box in (loc_box, drive_box, speed_box):
            lay.addWidget(box)
        # spare height (the table is shorter with MPPI) below the groups, not inside them
        lay.addStretch(1)
        close = QtWidgets.QPushButton('닫기')
        close.clicked.connect(dlg.hide)
        lay.addWidget(close, 0, QtCore.Qt.AlignRight)
        for cb, name in ((self.avoid_cb, 'avoid_enabled'), (self.reverse_cb, 'reverse_enabled'),
                         (self.drift_cb, 'drift_fix_enabled'), (self.keep_cb, 'escape_keep_speed')):
            cb.toggled.connect(lambda on, n=name, c=cb: self.set_pp_param(n, 'true' if on else 'false',
                                                                          c.text()))
        self.accel_sb.valueChanged.connect(
            lambda v: self.car_limit_changed('accel', v, '차 가속 한계'))
        self.alat_sb.valueChanged.connect(
            lambda v: self.car_limit_changed('steer_alat', v, '차 코너 한계'))
        self.decel_sb.valueChanged.connect(
            lambda v: self.car_limit_changed('stop_decel', v, '차 감속 한계'))
        self.grip_sb.valueChanged.connect(self.grip_changed)
        self.search_drive_cb.toggled.connect(self.apply_search_drive)
        self.search_speed.valueChanged.connect(self.apply_search_drive)
        self.amcl_mode_cb.currentIndexChanged.connect(lambda _: self.event_label.setText(
            f'AMCL {self.amcl_mode_cb.currentText().split(" (")[0]}: 위치 추정을 다시 켜면 적용돼요'))
        return dlg

    def car_limit_changed(self, name, value, label):
        """A 차 한계 box changed: into car_limits.yaml (the Mac panel, the editor and the next run
        use it too) and, while it drives, into the running autonomy."""
        if not save_car_limit(name, value):
            self.event_label.setText(f'{label}: 차 한계 파일에 저장하지 못했어요 ({car_limits_file()})')
            return self.set_pp_param(name, f'{value:.2f}', label)
        self.event_label.setText(f'{label} {value:.2f}: 차 한계 파일에 저장')
        self.set_pp_param(name, f'{value:.2f}', label)

    def grip_changed(self, value):
        """바닥 그립 box: into car_limits.yaml. Only the route plan uses it (pure_pursuit plans
        the route again with it when it starts), so not in the running autonomy."""
        ok = save_car_limit('grip', value)
        self.event_label.setText(
            (f'바닥 그립 {value:.2f}' if value else '바닥 그립(마찰원) 끔')
            + (': 차 한계 파일에 저장 — 자율주행을 다시 켜면 경로 속도에 반영돼요' if ok
               else f': 차 한계 파일에 저장하지 못했어요 ({car_limits_file()})'))

    def match_device(self):
        return 'cuda' if self.gpu_cb.isChecked() else 'cpu'

    def measure_grip(self):
        """바닥 그립 측정: the floor's tyre limit from today's run records (the latest day with
        records if none today), offered as the car corner limit. Also caps boost_steer_alat
        (the corner limit in full-throttle zones) at the same value: it overrides steer_alat
        there and was set for the rubber race floor. And sets grip, the route plan's friction
        circle (path_tools), to it: pure_pursuit plans routes with it when it starts."""
        try:
            from waypoint_nav import grip
        except ImportError:
            return self.warn('waypoint_nav에 grip 모듈이 없어요. colcon build --packages-select waypoint_nav 후 다시 해 보세요.')
        runs = os.path.join(WS, 'runs')
        paths = grip.todays_runs(runs)
        day_note = '오늘'
        if not paths:
            days = sorted({os.path.basename(p)[:8] for p in glob.glob(os.path.join(runs, '2*_*.csv'))})
            if not days:
                return self.warn('주행 기록(runs/)이 없어요. 먼저 달려 보세요.')
            paths = grip.todays_runs(runs, days[-1])
            day_note = f'{days[-1][:4]}-{days[-1][4:6]}-{days[-1][6:]}'
        res = grip.estimate(grip.read_runs(paths))
        car = load_car_limits()
        head = f'{day_note} 주행 기록 {len(paths)}개로 계산했어요.\n\n{res["why"]}'
        if res['suggest'] is None:
            return QtWidgets.QMessageBox.information(self, '바닥 그립 측정', head)
        new = res['suggest']
        boost = car['boost_steer_alat']
        q = (f'{head}\n\n바닥 그립 약 {res["grip"]:.1f} m/s² (여유 10%를 두면 {new:.2f}).\n\n'
             f'차 코너 한계: {car["steer_alat"]:.2f} → {new:.2f}')
        if boost > new:
            q += f'\n풀악셀 구간 코너 한계 (boost_steer_alat): {boost:.2f} → {new:.2f}'
        q += f'\n속도 계획 마찰원 (grip): {car["grip"]:g} → {new:.2f}' + (' (지금 꺼짐)' if not car['grip'] else '')
        over = self.over_grip(new)
        if over:
            q += '\n\n타이어는 앞뒤로도 그립 이상은 못 버텨서, 가감속 한계도 그립에 맞춰요:'
            q += ''.join(f'\n{label}: {old:.2f} → {new:.2f}' for _, label, old in over)
        q += ('\n\n바꿀까요? 차 한계 파일(car_limits.yaml)에 저장돼요.\n'
              '마찰원은 자율주행을 다시 켤 때 경로 속도를 다시 계산하며 반영돼요:\n'
              '경로 횡가속이 이보다 커도 잘리고, 코너 안에서는 남은 그립만큼만 가감속해요.')
        ans = QtWidgets.QMessageBox.question(self, '바닥 그립 측정', q)
        if ans != QtWidgets.QMessageBox.Yes:
            return
        self.alat_sb.setValue(new)              # saves and, while driving, applies (car_limit_changed)
        if boost > new:
            self.car_limit_changed('boost_steer_alat', new, '풀악셀 구간 코너 한계')
        self.grip_sb.setValue(new)              # the route plan's friction circle (grip_changed)
        self.cap_to_grip(new, over)
        self.event_label.setText(f'바닥 그립 {res["grip"]:.1f} m/s²: 차 코너 한계·바닥 그립 {new:.2f}로 저장'
                                 + (' (가감속 한계도 그립에 맞춤)' if over else '')
                                 + ' — 자율주행을 다시 켜면 경로 속도에 반영돼요')

    # the car's speed-up / slow-down limits: none may be above the floor grip (friction circle:
    # the tyres hold the same total whichever way the car is pushed)
    GRIP_CAPPED = (('accel', '차 가속 한계'), ('stop_decel', '차 감속 한계'),
                   ('boost_accel', '풀악셀 구간 가속 (boost_accel)'),
                   ('brake_decel', '풀브레이크 구간 감속 (brake_decel)'))

    def over_grip(self, grip):
        """[(name, label, value)] of the car limits above this grip (none when grip is 0 = off)."""
        if grip <= 0:
            return []
        car = load_car_limits()
        car['accel'], car['stop_decel'] = self.accel_sb.value(), self.decel_sb.value()
        return [(n, label, car[n]) for n, label in self.GRIP_CAPPED if car[n] > grip + 1e-9]

    def cap_to_grip(self, grip, over):
        """Lower the limits over_grip found to the grip (the boxes save and apply themselves)."""
        for name, label, _ in over:
            box = {'accel': self.accel_sb, 'stop_decel': self.decel_sb}.get(name)
            if box is not None:
                box.setValue(grip)
            else:
                self.car_limit_changed(name, grip, label)

    def set_pp_param(self, name, value, label):
        """Hand one changed option to the running autonomy (ros2 param set, in the background)."""
        if not self.procs['pp'].running() or self.drive_algo() != 'pure_pursuit':
            return   # the choice is fixed while autonomy runs, so this is what is running
        subprocess.Popen(['ros2', 'param', 'set', '/pure_pursuit', name, value],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        self.event_label.setText(f'{label}: {"켬" if value == "true" else "끔" if value == "false" else value}')

    def search_drive_value(self):
        """pure_pursuit search_drive_speed from the panel: 0 = stand still while relocalizing."""
        self.search_speed.setEnabled(self.search_drive_cb.isEnabled() and self.search_drive_cb.isChecked())
        return self.search_speed.value() if self.search_drive_cb.isChecked() else 0.0

    def apply_search_drive(self, *_):
        """Hand a changed setting to the running autonomy at once (ros2 param set, background)."""
        v = self.search_drive_value()
        self.set_pp_param('search_drive_speed', f'{v:.2f}',
                          '위치 찾는 동안 주행' + ('' if v == 0 else f' {v:.1f} m/s'))
        if v == 0 and self.procs['pp'].running():
            self.event_label.setText('위치 찾는 동안 주행: 끔')

    def toggle(self, key):
        pr = self.procs[key]
        if pr.running():
            if key == 'pp':
                self.ros.pp('estop')
            if key == 'slam':           # its recording ends with it
                self.bag_more = False
                self.procs['bag'].stop()
            pr.stop()
            return
        if key == 'slam' and self.procs['localize'].running():
            return self.warn('위치 추정(AMCL)을 먼저 끄세요. SLAM과 동시에 켜면 위치가 충돌해요.')
        if key == 'localize' and self.procs['slam'].running():
            return self.warn('SLAM을 먼저 끄세요. (맵은 저장했나요?)')
        if key in ('localize', 'pp') and not self.selected_map():
            return self.warn('맵이 없어요. SLAM으로 맵을 먼저 만들고 저장하세요.')
        if key == 'pp':
            if not self.procs['localize'].running():
                return self.warn('위치 추정을 먼저 켜세요.')
            if self.map_mismatch():
                return
            problem = waypoint_problem(self.map_cb.currentText(), self.wp_cb.currentData())
            if problem:
                return self.warn(problem)
        if key == 'localize' and self.procs['pp'].running():
            return self.warn('자율주행을 먼저 끄세요. 켜져 있는 자율주행은 처음 켤 때의 맵을 계속 써요.')
        cmds = {
            # the gamepad has its own button: it would otherwise hold /teleop whenever connected
            'bringup': 'ros2 launch f1tenth_stack bringup_launch.py use_joy:=false',
            'slam': f'ros2 launch slam_toolbox online_async_launch.py slam_params_file:={SLAM_PARAMS}',
            'localize': (f'ros2 launch waypoint_nav localize_launch.py map:={self.selected_map()} '
                         f'amcl:={self.amcl_mode_cb.currentData()[0]} scan_every:={self.amcl_mode_cb.currentData()[1]}'),
            # QT_FONT_DPI: the desktop text scale would crowd the RViz toolbar
            'rviz': f'env QT_FONT_DPI=60 rviz2 -d {WS}/f1tenth.rviz',
            'pp': ('ros2 run waypoint_nav pure_pursuit --ros-args '
                   f'-p waypoint_file:={self.wp_cb.currentData()} -p max_speed:={self.vmax.value():.2f} '
                   f'-p map_yaml:={self.selected_map()} '
                   f'-p avoid_enabled:={str(self.avoid_cb.isChecked()).lower()} '
                   f'-p reverse_enabled:={str(self.reverse_cb.isChecked()).lower()} '
                   f'-p search_drive_speed:={self.search_drive_value():.2f} '
                   f'-p drift_fix_enabled:={str(self.drift_cb.isChecked() and self.loc_algo() == "amcl").lower()} '
                   f'-p match_device:={self.match_device()} '
                   f'-p accel:={self.accel_sb.value():.2f} -p steer_alat:={self.alat_sb.value():.2f} '
                   f'-p stop_decel:={self.decel_sb.value():.2f} '
                   f'-p escape_keep_speed:={str(self.keep_cb.isChecked()).lower()}'),
        }
        # IEEE 2027 replacements (the combo boxes only offer them once their package is installed)
        if self.loc_algo() == 'aslam':
            # Cartographer needs <map>.carto.yaml (its .pbstream + where it sits on this map)
            carto = os.path.join(MAPS, 'carto', os.path.basename(self.selected_map()))
            if key == 'localize' and not os.path.exists(carto):
                return self.warn(f'이 맵의 Cartographer 맵(maps/carto/{os.path.basename(carto)})이 '
                                 '없어요.\nSLAM으로 맵을 만들고 저장하면 같이 만들어져요 '
                                 '(Carto 탭, 주행 시간만큼 걸려요).')
            cmds['localize'] = f'ros2 launch ieee_aslam active_slam_launch.py map:={self.selected_map()}'
        if self.drive_algo() == 'mppi':
            cmds['pp'] = ('ros2 run ieee_mppi mppi_controller --ros-args '
                          f'-p waypoint_file:={self.wp_cb.currentData()} '
                          f'-p map_yaml:={self.selected_map()} '
                          f'-p max_speed:={self.vmax.value():.2f} -p device:=cuda')
        if key == 'localize':
            self.loc_map = self.selected_map()
        if key == 'pp':
            self.pp_setup = (self.selected_map(), self.wp_cb.currentData())
        pr.start(cmds[key])
        self.tabs.setCurrentWidget(pr.log)
        if key == 'slam' and self.carto_ok:
            self.bag_session, self.bag_segs = None, []
            self.bag_start()
        if key == 'rviz':
            self.place_rviz()

    def map_mismatch(self):
        # AMCL keeps the map it was started with; pure pursuit and the scan matcher must use
        # the same one, or every pose they compare against the scan is wrong
        if self.selected_map() == self.loc_map:
            return False
        self.warn(f'위치 추정은 {os.path.basename(self.loc_map)[:-5]} 맵으로 켜져 있어요.\n'
                  '맵을 바꾸려면 위치 추정을 끄고 다시 켜세요.')
        return True

    def drive_problem(self):
        """Why the running autonomy must not start: it keeps the map and route it was started
        with, whatever the panel shows now."""
        pp_map, pp_wp = self.pp_setup
        now = (self.selected_map(), self.wp_cb.currentData())
        if (pp_map, pp_wp) != now:
            return ('화면에서 고른 맵·웨이포인트와 켜져 있는 자율주행의 설정이 달라요.\n'
                    f'자율주행: {map_label(pp_map)} / {os.path.basename(pp_wp or "") or "없음"}\n'
                    f'화면: {map_label(now[0])} / {os.path.basename(now[1] or "") or "없음"}\n'
                    '자율주행을 끄고 다시 켜세요.')
        if pp_map != self.loc_map:
            return (f'자율주행은 {map_label(pp_map)}, 위치 추정은 {map_label(self.loc_map)} 맵이에요.\n'
                    '같은 맵으로 맞춘 뒤 자율주행을 다시 켜세요.')
        return waypoint_problem(self.map_cb.currentText(), pp_wp)

    def save_map(self):
        if not self.procs['slam'].running():
            return self.warn('SLAM이 켜져 있을 때만 저장할 수 있어요.')
        name = self.map_name.text().strip() or time.strftime('map_%m%d_%H%M')
        if os.path.exists(f'{MAPS}/{name}.yaml') and QtWidgets.QMessageBox.question(
                self, '덮어쓰기', f'{name} 이(가) 이미 있어요. 덮어쓸까요?') != QtWidgets.QMessageBox.Yes:
            return
        self.procs['tool'].start(f'{WS}/save_map.sh {name}')
        self.tabs.setCurrentWidget(self.procs['tool'].log)
        QtCore.QTimer.singleShot(8000, self.reload_lists)
        # Cartographer map from the same drive: close the recording so far, build from all its
        # segments once save_map.sh is done (bag_tick), and keep recording in a new segment
        if self.procs['bag'].running() and self.bag_segs:
            self.carto_pending = (name, list(self.bag_segs))
            self.bag_more = True
            self.procs['bag'].stop()

    def bag_start(self):
        """Record the SLAM drive into a new segment of this run's folder."""
        if self.bag_session is None:
            kind = f'carto_{self.carto_rec_map}' if self.carto_rec_map else 'slam'
            self.bag_session = os.path.join(BAGS, time.strftime(f'{kind}_%m%d_%H%M%S'))
        os.makedirs(self.bag_session, exist_ok=True)
        seg = os.path.join(self.bag_session, f'seg_{len(self.bag_segs) + 1:02d}')
        self.bag_segs.append(seg)
        self.procs['bag'].start(f'ros2 bag record -o {seg} {BAG_TOPICS}')

    def carto_from_map(self):
        """Cartographer map for the selected map without the car (virtual drive on its route)."""
        m = self.selected_map()
        if not m:
            return self.warn('맵을 고르세요.')
        name = map_label(m)
        route = self.wp_cb.currentData()
        if waypoint_problem(name, route):           # the chosen route is not this map's: newest one
            routes = sorted(glob.glob(f'{WPS}/{glob.escape(name)}_*.csv'), key=os.path.getmtime)
            route = next((r for r in reversed(routes) if not waypoint_problem(name, r)), None)
        if not route:
            return self.warn(f'{name} 맵의 웨이포인트가 없어요. 가상의 차가 따라갈 경로가 필요해요.\n'
                             '"웨이포인트 편집"으로 먼저 만드세요.')
        if self.procs['carto'].running():
            return self.warn('Cartographer 맵을 만드는 중이에요. 끝난 뒤에 다시 누르세요.')
        if os.path.exists(os.path.join(MAPS, 'carto', name + '.yaml')) and QtWidgets.QMessageBox.question(
                self, 'Cartographer 맵', f'{name}의 Cartographer 맵이 이미 있어요. 다시 만들까요?'
        ) != QtWidgets.QMessageBox.Yes:
            return
        self.procs['carto'].start(f'ros2 run ieee_aslam carto_from_map.sh {name} {route}')
        self.tabs.setCurrentWidget(self.procs['carto'].log)
        self.event_label.setText(f'Cartographer 맵 만드는 중: {name}, {os.path.basename(route)} (맵 그림으로)')

    def toggle_carto_rec(self):
        """Record a drive on a map made earlier (위치 추정 on), then build its Cartographer map."""
        if self.carto_rec_map:
            name, self.carto_rec_map = self.carto_rec_map, None
            if self.bag_segs:
                self.carto_pending = (name, list(self.bag_segs))
            self.bag_more = False
            self.procs['bag'].stop()
            self.event_label.setText(f'녹화 끝: {name}의 Cartographer 맵을 만들어요 (Carto 탭)')
            return self.refresh()
        if self.procs['slam'].running():
            return self.warn('SLAM 중에는 "맵 저장"이 Cartographer 맵까지 만들어요.')
        if not self.procs['localize'].running() or not self.loc_map:
            return self.warn('위치 추정을 먼저 켜세요. 그 맵의 Cartographer 맵을 만들어요.')
        if self.procs['bag'].running():
            return self.warn('녹화가 아직 끝나는 중이에요. 잠시 뒤에 다시 누르세요.')
        self.carto_rec_map = map_label(self.loc_map)
        self.bag_session, self.bag_segs = None, []
        self.bag_start()
        self.event_label.setText(f'녹화 중: {self.carto_rec_map} 트랙을 천천히 1~2바퀴 돈 뒤 다시 누르세요')
        self.refresh()

    def bag_tick(self):
        """Called from refresh: follow the recording and start a waiting Cartographer build."""
        bag, carto = self.procs['bag'], self.procs['carto']
        if self.carto_rec_map and not self.procs['bringup'].running():
            self.toggle_carto_rec()    # the sensors are off: end the recording and build
        self.straight_tick()
        if (bag.running() and not bag.stopping and not self.carto_rec_map and not self.straight_stage
                and not self.procs['slam'].running()):
            bag.stop()                 # SLAM ended some other way
        if not bag.running() and self.bag_more and self.procs['slam'].running():
            self.bag_more = False
            self.bag_start()
        if self.carto_pending is None or self.procs['tool'].running():
            return
        if carto.running():            # an older build: the new one has every segment
            if not carto.stopping:
                carto.stop()
            return
        name, segs = self.carto_pending
        self.carto_pending = None
        if not os.path.exists(f'{MAPS}/{name}.yaml'):
            self.event_label.setText(f'{name} 맵 저장이 안 돼서 Cartographer 맵은 건너뛰었어요')
            return
        # carto_from_bag.sh waits for the segment just stopped to close
        carto.start(f'ros2 run ieee_aslam carto_from_bag.sh {name} ' + ' '.join(segs))
        self.event_label.setText(f'Cartographer 맵 만드는 중: {name} (Carto 탭, 주행 시간만큼 걸려요)')

    def straight_test(self):
        """직선 가감속 테스트: record, let straight_test drive straight ahead (speed up, brake,
        stop), then analyse the recording with accel_test (both in the 직선 tab)."""
        if self.remote:
            return self.warn('맥 제어판이 차를 잡고 있어요. 먼저 넘겨받으세요.')
        if self.straight_stage:
            return self.warn('직선 테스트가 아직 진행 중이에요 (직선 탭).')
        if self.estop:
            return self.warn('긴급 정지를 먼저 해제하세요.')
        if not self.procs['bringup'].running():
            return self.warn('드라이버를 먼저 켜세요.')
        if self.procs['pp'].running():
            return self.warn('자율주행을 먼저 끄세요. 둘 다 /drive로 차를 움직여요.')
        if self.procs['slam'].running() or self.procs['bag'].running():
            return self.warn('다른 녹화(SLAM, Carto 녹화)가 진행 중이에요. 끝난 뒤에 하세요.')
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle('직선 가감속 테스트')
        form = QtWidgets.QFormLayout(dlg)
        speed = QtWidgets.QDoubleSpinBox()
        speed.setRange(1.0, 6.0)
        speed.setSingleStep(0.5)
        speed.setValue(3.0)
        speed.setSuffix(' m/s')
        brake = QtWidgets.QComboBox()
        brake.addItem('최대 제동 (속도 0 명령, 정지/AEB와 같음)', 0.0)
        for d in (3.0, 4.0, 5.0, 6.0):
            brake.addItem(f'{d:.0f} m/s² 로 감속 명령 (경로 제동처럼)', d)
        form.addRow('목표 속도', speed)
        form.addRow('제동', brake)
        note = QtWidgets.QLabel(
            '차가 지금 보는 방향으로 똑바로 출발해요 (2초 카운트다운).\n'
            '· 앞에 벽이나 박스가 있는 긴 직선, 차 폭 양옆 여유 확인\n'
            '· 앞 공간이 모자라면 목표 속도를 알아서 낮추고, 벽 1 m 앞까지 멈출 여유를 둬요\n'
            '· 차 앞이나 옆에 사람이 같이 걸으면 분석이 틀려져요\n'
            '· 멈추려면: 긴급 정지, 또는 조이스틱을 켜 두고 RB (자율 명령보다 우선)')
        note.setWordWrap(True)
        form.addRow(note)
        buttons = QtWidgets.QDialogButtonBox()
        buttons.addButton('출발', QtWidgets.QDialogButtonBox.AcceptRole)
        buttons.addButton('취소', QtWidgets.QDialogButtonBox.RejectRole)
        buttons.accepted.connect(dlg.accept)
        buttons.rejected.connect(dlg.reject)
        form.addRow(buttons)
        if dlg.exec_() != QtWidgets.QDialog.Accepted:
            return
        if self.manual:
            self.toggle_manual()   # manual mode holds /teleop (priority 100) at speed 0
        self.straight_bag = os.path.join(BAGS, time.strftime('accel_%m%d_%H%M%S'))
        os.makedirs(BAGS, exist_ok=True)
        self.straight_stage = 'record'
        self.procs['bag'].start(f'ros2 bag record -o {self.straight_bag} {BAG_TOPICS} /straight_test/phase')
        cmd = ('ros2 run waypoint_nav straight_test --ros-args '
               f'-p target_speed:={speed.value():.2f} -p brake_decel:={brake.currentData():.1f}')
        pr = self.procs['straight']
        self.tabs.setCurrentWidget(pr.log)
        self.event_label.setText(f'직선 테스트: 녹화 시작, 곧 출발 (목표 {speed.value():.1f} m/s)')

        def go():   # once the recording runs
            if self.straight_stage != 'record':
                return
            if self.estop or not self.procs['bag'].running():
                self.straight_stage = 'drive'          # never drove: just end the recording
                return self.refresh()
            self.straight_stage = 'drive'
            pr.start(cmd)
        QtCore.QTimer.singleShot(1500, go)

    def straight_tick(self):
        """Called from refresh: end the recording once the drive is over, then analyse it."""
        stage, pr, bag = self.straight_stage, self.procs['straight'], self.procs['bag']
        if stage == 'drive' and not pr.running():
            self.straight_stage = 'closing'
            if bag.running():
                QtCore.QTimer.singleShot(1000, bag.stop)   # the stop itself on the recording too
            else:
                self.refresh()
        elif stage == 'closing' and not bag.running():
            if not os.path.exists(os.path.join(self.straight_bag, 'metadata.yaml')):
                self.straight_stage = None
                self.event_label.setText('직선 테스트: 녹화가 안 됐어요 (녹화 로그 확인)')
                return
            self.straight_stage = 'analyse'
            self.event_label.setText('직선 테스트: 분석 중 (직선 탭, 1분쯤)')
            pr.start(f'ros2 run waypoint_nav accel_test {self.straight_bag}')
        elif stage == 'analyse' and not pr.running():
            self.straight_stage = None
            self.event_label.setText(f'직선 테스트 끝: 결과는 직선 탭, 그래프는 '
                                     f'bags/{os.path.basename(self.straight_bag)}/accel_test.png')
            QtCore.QTimer.singleShot(0, self.offer_straight_result)

    def offer_straight_result(self):
        """After a 직선 가감속 테스트: offer what it measured as the car's accel / decel limits."""
        try:
            with open(os.path.join(self.straight_bag, 'accel_test.json')) as f:
                summary = json.load(f)
        except (OSError, ValueError, TypeError):
            return
        boxes = (('accel', '차 가속 한계', self.accel_sb), ('brake', '차 감속 한계', self.decel_sb))
        offers, lines = [], []
        for kind, label, sb in boxes:
            x = summary.get(kind) or {}
            if x.get('suggest') is None:
                lines.append(f'{label}: 바퀴가 안 미끄러진 이벤트가 없어서 추천 없음 '
                             f'({x.get("n", 0)}개 중 {x.get("n_slip", 0)}개 미끄러짐)')
                continue
            new = min(max(float(x['suggest']), sb.minimum()), sb.maximum())
            grip = self.grip_sb.value()
            capped = 0 < grip < new
            new = grip if capped else new
            lines.append(f'{label}: 측정 {x["rate"]:.1f} m/s² → 추천 {new:.2f} (지금 {sb.value():.2f})'
                         + (f', {x["slip_rate"]:.1f}부터 미끄러짐' if x.get('slip_rate') else '')
                         + (f'\n   (바닥 그립 {grip:.2f}에 맞춤: 마찰원 안에서는 그 이상 못 써요)' if capped else ''))
            if abs(new - sb.value()) > 1e-6:
                offers.append((sb, new))
        text = '직선 가감속 테스트 결과 (라이다 기준, 여유 10%):\n\n' + '\n'.join(lines)
        if not offers:
            return QtWidgets.QMessageBox.information(self, '직선 가감속 테스트', text)
        if QtWidgets.QMessageBox.question(
                self, '직선 가감속 테스트', text + '\n\n추천값을 주행 설정에 적용할까요? '
                '(차 한계 파일에 저장, 주행 중이면 바로 적용)') != QtWidgets.QMessageBox.Yes:
            return
        for sb, new in offers:
            sb.setValue(new)        # saves and applies (car_limit_changed)

    def edit_waypoints(self):
        if not self.selected_map():
            return self.warn('맵이 없어요.')
        # the editor plans with this panel's max speed, so its speeds and brake points match the car
        self.procs['editor'].start(f'ros2 run waypoint_nav waypoint_editor {self.selected_map()} '
                                   f'--vmax {self.vmax.value():.2f}')
        self.tabs.setCurrentWidget(self.procs['editor'].log)

    def delete_map(self):
        m = self.selected_map()
        if not m:
            return self.warn('지울 맵이 없어요.')
        name = map_label(m)
        if self.procs['localize'].running() and self.loc_map == m:
            return self.warn(f'위치 추정이 {name} 맵으로 켜져 있어요. 위치 추정을 끄고 지우세요.')
        if self.procs['pp'].running() and self.pp_setup[0] == m:
            return self.warn(f'자율주행이 {name} 맵으로 켜져 있어요. 자율주행을 끄고 지우세요.')
        mine, wps = map_files(m)
        exts = ' '.join(('carto' if os.path.dirname(p).endswith('/carto') else '')
                        + os.path.basename(p)[len(name):] for p in mine)
        if QtWidgets.QMessageBox.question(
                self, '맵 삭제', f'{name} 맵을 지울까요?\n맵: {exts}\n'
                f'웨이포인트: {", ".join(os.path.basename(p) for p in wps) or "없음"}\n'
                '→ maps/휴지통/ 으로 옮겨요 (되살릴 수 있어요)') != QtWidgets.QMessageBox.Yes:
            return
        # moved, not deleted, so a wrong click can be undone
        dest = os.path.join(MAPS, '휴지통', f'{time.strftime("%m%d_%H%M%S")}_{name}')
        os.makedirs(dest, exist_ok=True)
        for p in mine + wps:
            # carto/<name>.yaml keeps its folder: the map's own <name>.yaml has the same name
            sub = 'carto' if os.path.dirname(p) == os.path.join(MAPS, 'carto') else ''
            os.makedirs(os.path.join(dest, sub), exist_ok=True)
            shutil.move(p, os.path.join(dest, sub, os.path.basename(p)))
        self.procs['tool'].log.appendPlainText(f'[맵 삭제] {name} → {dest}\n')
        self.reload_lists()

    def edit_map(self):
        if not self.selected_map():
            return self.warn('맵이 없어요.')
        pr = self.procs['map_editor']
        if pr.running():
            return self.warn('맵 편집기가 이미 열려 있어요. 닫은 뒤 다시 눌러 주세요.')
        cmd = f'ros2 run waypoint_nav map_editor {self.selected_map()}'
        # show the route only if it was made for this map
        if self.wp_cb.currentText().startswith(self.map_cb.currentText()):
            cmd += f' --waypoints {self.wp_cb.currentData()}'
        pr.start(cmd)
        self.tabs.setCurrentWidget(pr.log)

    def relocalize(self):
        if not self.procs['localize'].running():
            return self.warn('위치 추정이 켜져 있어야 해요.')
        if self.map_mismatch():
            return
        self.procs['tool'].start(
            f'ros2 run waypoint_nav global_localize --ros-args -p map:={self.selected_map()} '
            f'-p match_device:={self.match_device()}')
        self.tabs.setCurrentWidget(self.procs['tool'].log)

    def go(self):
        # manual mode publishes on /teleop (priority 100) even at speed 0, which would hold
        # the car still under the autonomous commands
        if self.manual:
            self.toggle_manual()
        problem = self.drive_problem() if self.procs['pp'].running() else None
        if problem:
            return self.warn(problem)
        self.ros.pp('go')

    def toggle_manual(self):
        self.manual = not self.manual
        self.target = self.speed = 0.0
        if self.manual:
            self.procs['joy'].stop()   # both drive /teleop: never run them together
        self.setFocus()
        self.refresh()

    def toggle_joy(self):
        pr = self.procs['joy']
        if pr.running():
            self.stop_joy()
            return
        if self.estop:
            return self.warn('긴급 정지를 먼저 해제하세요.')
        if not self.procs['bringup'].running():
            return self.warn('드라이버를 먼저 켜세요.')
        if self.manual:
            self.toggle_manual()
        self.tabs.setCurrentWidget(pr.log)
        # the server may be reading the pad for its pad commands, and one pad cannot be opened
        # twice: stop that reader (the server leaves the pad alone while this one publishes /joy)
        if subprocess.run(['pkill', '-INT', '-f', 'f710_xinput'], check=False).returncode == 0:
            pr.log.appendPlainText('[패드 명령용 읽기를 끄고 1.5초 뒤 켜요]\n')
            QtCore.QTimer.singleShot(1500, lambda: pr.start('ros2 launch f1tenth_stack joy_launch.py'))
            return
        pr.start('ros2 launch f1tenth_stack joy_launch.py')

    def stop_joy(self):
        if self.procs['joy'].running():
            self.procs['joy'].stop()
            self.brake_until = time.monotonic() + 0.5   # the last stick command must not linger

    def toggle_estop(self):
        self.estop = not self.estop
        if self.estop:
            self.ros.pp('estop')
            if self.straight_stage in ('record', 'drive'):
                self.straight_stage = 'drive'      # the recording ends once it has stopped
                self.procs['straight'].stop()
            self.target = self.speed = 0.0
            self.stop_joy()   # LB would otherwise still reach /teleop alongside the zeros
        if self.remote:
            # brake here at once (tick), and have the server brake and show it on the Mac too
            self.estop_req_t = time.time()
            try:
                with open(ESTOP_REQ, 'w') as f:
                    f.write('on' if self.estop else 'off')
            except OSError:
                pass
        self.refresh()

    def request_takeover(self):
        if QtWidgets.QMessageBox.question(
                self, '제어 가져오기', '맥 제어판 연결을 끊고 여기서 제어할까요?\n'
                '켜져 있는 프로그램과 자율주행은 그대로 계속돼요.') != QtWidgets.QMessageBox.Yes:
            return
        try:
            with open(TAKEOVER_REQ, 'w') as f:
                f.write(str(os.getpid()))
        except OSError as e:
            return self.warn(f'요청을 쓰지 못했어요: {e}')
        QtCore.QTimer.singleShot(3000, self.check_takeover)

    def check_takeover(self):
        if self.remote:   # the server polls every 0.3 s: it is stuck or gone
            self.warn('서버가 응답하지 않아요.\n터미널에서 systemctl --user stop panel_server 를 실행하면 '
                      '여기서 이어받아요.')

    def follow_pad_command(self):
        """A pad command the server read while this panel drives: do what the same button here does.
        With no screen and no network the pad is the only way left to work the car."""
        try:
            with open(PAD_REQ) as f:
                name = f.read().strip()
            os.remove(PAD_REQ)
        except OSError:
            return
        self.procs['joy'].log.appendPlainText(f'[패드 명령] {name}\n')
        if name == 'relocalize':
            self.relocalize()
        elif name == 'go':
            self.go()
        elif name == 'stop':
            self.ros.pp('stop')
        elif name == 'estop' and not self.estop:
            self.toggle_estop()
        elif name == 'estop_release' and self.estop:
            self.toggle_estop()

    def follow_server_estop(self):
        """While inactive, show the server's E-STOP (pressed on the Mac or here)."""
        try:
            if os.path.getmtime(ESTOP_STATE) <= self.estop_req_t:
                return   # the server has not answered the last press here yet
            with open(ESTOP_STATE) as f:
                on = f.read().strip() == 'on'
        except (OSError, ValueError):
            return
        if on != self.estop:
            self.estop = on
            self.refresh()

    # ---------- keyboard (manual mode) ----------
    def eventFilter(self, obj, ev):
        # a click on a 위치 추정 / 주행 제어 box locked by its running program (refresh). Disabled
        # widgets get no clicks, but the application filter still sees them
        if ev.type() == QtCore.QEvent.MouseButtonPress and not self.remote:
            box = obj.parentWidget() if isinstance(obj, QtWidgets.QPushButton) else None
            locked = box is not None and not box.isEnabled()
        else:
            locked = False
        if locked and box in (self.loc_algo_box, self.drive_algo_box):
            text = ('위치 추정이 켜져 있어요. 바꾸려면 먼저 끄세요.' if box is self.loc_algo_box
                    else '자율주행이 켜져 있어요. 주행 제어를 바꾸려면 먼저 자율주행을 끄세요.')
            QtCore.QTimer.singleShot(0, lambda: self.warn(text))   # not inside the event delivery
            return True
        if ev.type() == QtCore.QEvent.KeyPress and self.manual and self.isActiveWindow():
            if isinstance(QtWidgets.QApplication.focusWidget(),
                          (QtWidgets.QLineEdit, QtWidgets.QAbstractSpinBox)):
                return False   # typing in a field
            if ev.isAutoRepeat():
                return True
            k = ev.key()
            if k == QtCore.Qt.Key_W:
                self.target = kt.step_speed(self.target, 1)
            elif k == QtCore.Qt.Key_S:
                self.target = kt.step_speed(self.target, -1)
            elif k == QtCore.Qt.Key_A:
                self.steer = kt.clamp(self.steer + kt.STEER_STEP, kt.MAX_STEER)
            elif k == QtCore.Qt.Key_D:
                self.steer = kt.clamp(self.steer - kt.STEER_STEP, kt.MAX_STEER)
            elif k == QtCore.Qt.Key_X:
                self.steer = 0.0
            elif k == QtCore.Qt.Key_Space:
                self.target = 0.0
            elif k == QtCore.Qt.Key_B:
                self.target = self.speed = 0.0
            else:
                return False
            return True
        return False

    # ---------- loops ----------
    def set_remote(self, on):
        """While the Mac panel's server runs, stop driving and grey out the controls instead of
        closing: two /teleop publishers would fight. Status and logs keep updating."""
        self.remote = on
        if on:
            self.manual = False
            self.target = self.speed = 0.0
            self.stop_joy()
            self.hand_over()
        self.scroll.setEnabled(not on)
        # E-STOP stays live: with the Mac out of reach this is the only stop at the car
        for b in (self.manual_btn, self.joy_btn):
            b.setEnabled(not on)
        self.take_btn.setVisible(on)
        self.setWindowTitle('F1TENTH 제어판 (맥 원격 제어 중 - 비활성)' if on else 'F1TENTH 제어판')
        self.refresh()

    def hand_over(self):
        """Tell the server which programs are running so the Mac can turn them off."""
        if self.straight_stage in ('record', 'drive'):
            self.procs['straight'].stop()      # a test drive is not handed over
        procs = {k: p.pgid() for k, p in self.procs.items() if p.pgid() is not None}
        out = {k: self.procs[k].out for k in procs if self.procs[k].adopted and self.procs[k].out}
        for k, (pgid, path) in self.passthrough.items():
            if group_alive(pgid):
                procs[k] = pgid
                if path:
                    out[k] = path
        self.passthrough = {}
        h = {'from': 'panel', 'procs': procs, 'out': out, 'loc_map': self.loc_map,
             'pp_setup': list(self.pp_setup), 'estop': self.estop}
        try:
            with open(HANDOFF + '.tmp', 'w') as f:
                json.dump(h, f)
            os.replace(HANDOFF + '.tmp', HANDOFF)
        except OSError:
            pass
        self.estop = False   # the server keeps braking if this panel was

    def take_over(self):
        """The Mac disconnected: adopt what panel_server.py left running."""
        h = read_handoff()
        if not h:
            return
        outs = h.get('out') or {}
        # panel_server.py starts only MAGP's AMCL and pure pursuit (no IEEE choice there yet)
        if 'localize' in (h.get('procs') or {}):
            self.loc_algo_grp.button(0).setChecked(True)
        if 'pp' in (h.get('procs') or {}):
            self.drive_algo_grp.button(0).setChecked(True)
        for k, pgid in (h.get('procs') or {}).items():
            if k in self.procs:
                self.procs[k].adopt(int(pgid), outs.get(k))
            else:
                self.passthrough[k] = (int(pgid), outs.get(k))
        if h.get('loc_map'):
            self.loc_map = h['loc_map']
        if h.get('pp_setup') and any(h['pp_setup']):
            self.pp_setup = tuple(h['pp_setup'])
        if h.get('estop'):
            self.estop = True
        self.refresh()

    def tick(self):
        if self.remote and not self.estop:
            return   # panel_server.py publishes /teleop; an E-STOP is braked from here too
        now = time.monotonic()
        dt, self.last_t = now - self.last_t, now
        if self.estop or now < self.brake_until:
            self.ros.teleop(0.0, 0.0)   # priority 100: overrides everything, brakes
        elif self.manual:
            if self.speed != 0.0:
                self.stopped_at = now
            if not (self.speed == 0.0 and self.target != 0.0
                    and now - self.stopped_at < kt.REVERSE_HOLD):
                self.speed = kt.ramp(self.speed, self.target, dt)
            cmd = kt.floor_speed(self.speed, self.steer)
            self.ros.teleop(cmd, self.steer)

    def refresh_status(self):
        r, now = self.ros, time.monotonic()
        if remote_server_running() != self.remote:
            self.set_remote(not self.remote)
        if not self.remote:
            self.take_over()
            self.follow_pad_command()
        else:
            self.follow_server_estop()
        if any(p.adopted for p in self.procs.values()):
            self.refresh()   # adopted programs send no exit signal
        while r.events:
            text = r.events.pop(0)
            stamped = time.strftime('%H:%M:%S ') + text
            self.event_label.setText(stamped)
            self.procs['pp'].log.appendPlainText(f'[event] {stamped}')

        def put(k, text, ok):
            color = {True: '#2e7d32', False: '#c62828', None: '#f9a825'}[ok]
            self.st[k].setText(text)
            self.st[k].setStyleSheet(f'{STATUS_CARD} background:{color}')
        core = r.core
        fresh = core is not None and now - r.core_t < 1.0
        if fresh:
            v = core.voltage_input
            if self.rest_v is None:
                self.rest_v = v
            elif max(abs(core.current_input), abs(core.current_motor)) < REST_CURRENT:
                self.rest_v += 0.03 * (v - self.rest_v)   # ~10 s time constant at this 0.3 s timer
            cells = self.cells_cb.currentData()
            soc = 5 * round(battery_percent(self.rest_v, cells) / 5)   # VESC reads in 0.1 V: about 5 % steps
            put('battery', f'{v:.1f} V\n약 {soc}%',
                True if v >= 3.7 * cells else (None if v >= 3.5 * cells else False))
            put('vesc', f'fault {core.fault_code}', core.fault_code == 0)
            put('speed', f'{core.speed / ERPM_GAIN:+.2f}', True)
        else:
            self.rest_v = None   # VESC off: the pack may be swapped before it returns
            put('battery', '-', False)
            put('vesc', '연결 없음', False)
            put('speed', '-', False)
        ready = now - r.pp_status_t < 2.0
        self.pp_dot.set_color('#2e7d32' if ready else '#f9a825' if self.procs['pp'].running() else DOT_OFF)
        hz = len(r.scan_times)
        put('lidar', f'{hz} Hz', True if hz >= 30 else (None if hz > 0 else False))
        pose = r.pose()
        if pose:
            put('pose', f'({pose[0]:.1f}, {pose[1]:.1f})\n{math.degrees(pose[2]):.0f}°', True)
        else:
            put('pose', '없음', None)
        live = self.procs['joy'].running() and now - r.joy_t < 1.0
        if live != self.joy_live:
            self.joy_live = live
            self.refresh()

    def refresh(self):
        for key, b in self.run_btn.items():
            pr = self.procs[key]
            on = pr.running()
            if not on:
                pr.stopping = False   # an adopted program ended
            stopping = on and pr.stopping
            b.setText(f'{self.run_name[key]} (끄는 중)' if stopping else self.run_name[key])
            b.setEnabled(not stopping)
            b.setStyleSheet('background:#2e7d32; color:white' if on and not stopping else '')
        pp_on = self.procs['pp'].running()
        self.pp_btn.setText('자율주행 끄기' if pp_on else '자율주행 준비')
        self.go_btn.setEnabled(pp_on and not self.estop)
        self.stop_btn.setEnabled(pp_on)
        # the running program keeps the choice it was started with
        self.loc_algo_box.setEnabled(not self.procs['localize'].running())
        self.drive_algo_box.setEnabled(not pp_on)
        self.manual_btn.setStyleSheet('background:#1565c0' if self.manual else '')
        # blue while on; amber while on but the pad sends nothing
        joy_on = self.procs['joy'].running()
        self.joy_btn.setStyleSheet(('background:#1565c0' if self.joy_live else 'background:#f9a825')
                                   if joy_on else '')
        self.estop_btn.setText('긴급 정지 해제' if self.estop else '긴급 정지')
        self.estop_btn.setStyleSheet(
            ('background:#555;' if self.estop else 'background:#c62828;')
            + ' color:white; font-weight:bold')
        if getattr(self, 'carto_rec_btn', None) is not None:
            rec = self.carto_rec_map is not None
            self.carto_rec_btn.setText('녹화 끝 → Carto 맵 만들기' if rec else 'Carto 맵: 주행 녹화')
            self.carto_rec_btn.setStyleSheet('background:#f9a825' if rec else '')   # not E-STOP red
        self.bag_tick()

    def closeEvent(self, ev):
        if self.remote:   # the Mac panel owns the programs and the car now
            ev.accept()
            return
        running = [p.name for p in self.procs.values() if p.running()]
        if running and QtWidgets.QMessageBox.question(
                self, '종료', '실행 중인 것을 모두 끄고 종료할까요?\n' + ', '.join(running)
        ) != QtWidgets.QMessageBox.Yes:
            ev.ignore()
            return
        self.ros.pp('estop')
        for _ in range(5):
            self.ros.teleop(0.0, 0.0)
        for p in self.procs.values():
            p.stop()
        deadline = time.monotonic() + 10
        while any(p.running() for p in self.procs.values()) and time.monotonic() < deadline:
            QtWidgets.QApplication.processEvents()
            time.sleep(0.05)
        ev.accept()


def apply_style(app):
    font = app.font()
    font.setPointSizeF(font.pointSizeF() * FONT_SCALE)
    app.setFont(font)
    # the card border is drawn here so the layout margins measure from it: with the platform
    # style, tight margins let buttons and combo boxes stick out past the border
    app.setStyleSheet('QPushButton { padding: 1px 6px; }'
                      'QGroupBox { border: 1px solid palette(mid); border-radius: 5px;'
                      ' margin-top: 1.2em; }'
                      'QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 2px; }'
                      # log tabs: tight padding so more of them fit without scrolling the tab bar
                      'QTabBar::tab { padding: 3px 4px; margin-right: 1px; border: 1px solid palette(mid);'
                      ' border-bottom: none; border-top-left-radius: 4px; border-top-right-radius: 4px;'
                      ' background: palette(button); }'
                      'QTabBar::tab:selected { background: palette(base); font-weight: bold; }')


def main():
    app = QtWidgets.QApplication(sys.argv)
    apply_style(app)
    w = Panel()
    # rclpy.init (inside Panel) installs its own SIGINT/SIGTERM handlers that only shut the
    # ROS context down and leave the Qt window running: make Ctrl+C / kill end the process
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    w.fit_to_screen()
    w.show()
    code = app.exec_()
    # child programs are already stopped by closeEvent. Tearing down rclpy while its spin
    # thread runs aborts or hangs the interpreter, so leave right away instead.
    sys.stdout.flush()
    os._exit(code)


if __name__ == '__main__':
    main()
