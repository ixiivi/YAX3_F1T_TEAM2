"""car_limits.yaml: one file of car limits for pure_pursuit, the editor and the panel."""
import os

import pytest

from waypoint_nav import car_limits as cl
from conftest import WS

REAL = os.path.join(WS, 'car_limits.yaml')


def test_the_workspace_file_has_every_limit_as_a_number():
    import yaml
    with open(REAL, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    assert set(cl.DEFAULTS) <= set(data)
    assert all(isinstance(data[k], (int, float)) and data[k] >= 0 for k in cl.DEFAULTS)
    assert cl.load_car_limits(REAL) == {k: float(data[k]) for k in cl.DEFAULTS}


def test_a_missing_or_broken_file_or_value_falls_back_to_the_defaults(tmp_path):
    assert cl.load_car_limits(str(tmp_path / 'none.yaml')) == cl.DEFAULTS
    bad = tmp_path / 'bad.yaml'
    bad.write_text('accel: [\n')
    assert cl.load_car_limits(str(bad)) == cl.DEFAULTS
    bad.write_text('- a list\n')
    assert cl.load_car_limits(str(bad)) == cl.DEFAULTS
    some = tmp_path / 'some.yaml'
    some.write_text('accel: 5.5\nsteer_alat: fast\nstop_decel: -1\nbrake_decel: .nan\nextra: 3\n')
    assert cl.load_car_limits(str(some)) == dict(cl.DEFAULTS, accel=5.5)


def test_saving_one_value_keeps_the_comments_and_the_others(tmp_path):
    f = tmp_path / 'car.yaml'
    f.write_text('# header\n\n# about accel\naccel: 7.0   # max\nsteer_alat: 12.0\n')
    assert cl.save_car_limit('accel', 6.25, str(f))
    assert f.read_text() == '# header\n\n# about accel\naccel: 6.25   # max\nsteer_alat: 12.0\n'
    assert cl.save_car_limit('stop_decel', 3.0, str(f))           # not there yet: appended
    assert cl.load_car_limits(str(f)) == dict(cl.DEFAULTS, accel=6.25, steer_alat=12.0, stop_decel=3.0)
    assert [p.name for p in tmp_path.iterdir()] == ['car.yaml']     # no temp file left behind
    with pytest.raises(KeyError):
        cl.save_car_limit('max_speed', 3.0, str(f))


def test_saving_into_a_missing_file_starts_from_the_defaults(tmp_path):
    f = tmp_path / 'car.yaml'
    assert cl.save_car_limit('steer_alat', 9.0, str(f))
    assert cl.load_car_limits(str(f)) == dict(cl.DEFAULTS, steer_alat=9.0)
    assert not cl.save_car_limit('accel', 5.0, str(tmp_path / 'no_dir' / 'car.yaml'))


def test_the_file_is_found_through_the_environment(tmp_path, monkeypatch):
    f = tmp_path / 'sim.yaml'
    f.write_text('accel: 4.0\n')
    monkeypatch.setenv('MAGP_CAR_LIMITS', str(f))
    assert cl.car_limits_file() == str(f)
    assert cl.load_car_limits()['accel'] == 4.0
    monkeypatch.delenv('MAGP_CAR_LIMITS')
    assert cl.car_limits_file() == os.path.expanduser('~/MAGP/MAGP/car_limits.yaml')
