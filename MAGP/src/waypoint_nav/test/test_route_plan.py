"""route_plan: a route's files read without the editor (the control panel's 실제 상한 line)."""
import json

from conftest import waypoint_path

from waypoint_nav import route_plan as rp


def test_top_speed_is_the_highest_planned_speed_in_the_csv(tmp_path):
    f = tmp_path / 'r_wp.csv'
    f.write_text('x,y,speed,zone,mark\n0,0,1.5,,\n1,0,3.25,boost,boost\n2,0,2.0,,\n')
    assert rp.route_top_speed(str(f)) == 3.25
    assert rp.route_top_speed(waypoint_path('lobby')) > 0
    assert rp.route_top_speed(str(tmp_path / 'none.csv')) is None
    (tmp_path / 'bad.csv').write_text('x,y\n0,0\n')
    assert rp.route_top_speed(str(tmp_path / 'bad.csv')) is None


def test_the_plan_is_read_only_while_it_belongs_to_the_csv(tmp_path):
    f = tmp_path / 'r_wp.csv'
    f.write_text('x,y,speed\n0,0,1.0\n1,0,1.0\n')
    assert rp.saved_plan(str(f)) == {}                       # no edit file
    edit = tmp_path / 'r_wp.edit.json'
    edit.write_text(json.dumps({'csv_sha1': rp.file_sha1(str(f)), 'plan': {'alat': 3, 'alon': 5.5}}))
    assert rp.saved_plan(str(f)) == {'alat': 3.0, 'alon': 5.5}
    f.write_text(f.read_text() + '2,0,1.0\n')                 # the CSV changed afterwards
    assert rp.saved_plan(str(f)) == {}
    assert rp.edit_path('/a/b_wp.csv') == '/a/b_wp.edit.json'
