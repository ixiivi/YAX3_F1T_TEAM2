"""차 한계 (car limits): what the car itself can do, kept in one file for every program.

~/MAGP/MAGP/car_limits.yaml (or the file $MAGP_CAR_LIMITS names) holds them:
- pure_pursuit takes its defaults from it (a -p on the command line still wins), so the Jetson
  panel, the Mac panel's server and a plain ros2 run all drive with the same limits,
- the waypoint editor plans full throttle, full brake and the slow-down after a back-to-track mark
  with it (through path_tools),
- the control panel shows the values it has boxes for and writes them back when changed.
The route plan (경로 횡가속, 경로 가속, ...) is not here: it is saved with each route in
<route>.edit.json. The car follows the lower of the two.

Only PyYAML: the panel imports this without scipy.
"""
import math
import os
import re

import yaml

# used where the file, or a value in it, is missing or not a number >= 0
DEFAULTS = {
    'accel': 7.0,              # [m/s^2] speed-up (pure_pursuit accel)
    'steer_alat': 12.0,        # [m/s^2] corner speed from the steering about to be used, 0 = off
    'boost_steer_alat': 8.0,   # [m/s^2] the same in a full-throttle zone, 0 = off
    'stop_decel': 3.3,         # [m/s^2] plain slow-down
    'boost_accel': 6.0,        # [m/s^2] speed-up in a full-throttle zone
    'brake_decel': 4.0,        # [m/s^2] slow-down in a full-brake zone
    'grip': 0.0,               # [m/s^2] floor grip for the route plan's friction circle, 0 = off
}


# the route plan's speed-up / slow-down: this share of the car's accel / stop_decel (path_tools
# plans with it, pure_pursuit re-plans every route with it when it starts)
PLAN_SHARE = 0.9


def car_limits_file():
    """The car limits file: $MAGP_CAR_LIMITS when set (tests, the simulator), else the workspace's."""
    return os.environ.get('MAGP_CAR_LIMITS') or os.path.expanduser('~/MAGP/MAGP/car_limits.yaml')


def load_car_limits(path=None):
    """{name: value} for every name in DEFAULTS: the file's value where it is a number >= 0,
    else the default. Never raises: a broken file must not keep the car from driving."""
    limits = dict(DEFAULTS)
    try:
        with open(path or car_limits_file(), encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError, UnicodeDecodeError):
        return limits
    if not isinstance(data, dict):
        return limits
    for name in DEFAULTS:
        try:
            value = float(data[name])
        except (KeyError, TypeError, ValueError):
            continue
        if math.isfinite(value) and value >= 0.0:
            limits[name] = value
    return limits


def save_car_limit(name, value, path=None):
    """Write one value into the file, keeping its comments and the other values. A missing file
    is made from DEFAULTS first. Replaces the file in one step, so a reader never sees half of it.
    Returns False when it could not be written."""
    if name not in DEFAULTS:
        raise KeyError(name)
    path = path or car_limits_file()
    try:
        with open(path, encoding='utf-8') as f:
            lines = f.read().splitlines()
    except FileNotFoundError:
        lines = [f'{k}: {v}' for k, v in DEFAULTS.items()]
    except (OSError, UnicodeDecodeError):
        return False
    text = f'{float(value):g}'
    line_re = re.compile(rf'^(\s*{re.escape(name)}\s*:\s*)([^#]*?)(\s*#.*)?$')
    for i, line in enumerate(lines):
        m = line_re.match(line)
        if m:
            lines[i] = m.group(1) + text + (m.group(3) or '')
            break
    else:
        lines.append(f'{name}: {text}')
    tmp = f'{path}.tmp{os.getpid()}'
    try:
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write('\n'.join(lines) + '\n')
        os.replace(tmp, path)
    except OSError:
        try:
            os.remove(tmp)
        except OSError:
            pass
        return False
    return True
