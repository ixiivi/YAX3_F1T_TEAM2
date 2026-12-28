"""A route's own files, read without the editor (no matplotlib or scipy): the control panel uses
this to show which limit, the route plan or the car's, actually holds the car back.

<route>.csv       x,y,speed[,zone,mark]: the planned speed at every waypoint
<route>.edit.json what the waypoint editor keeps beside it, with 'plan': the route plan values the
                  speeds were computed from (vmax, vmin, alat, alon, abrake, aboost, afull)
"""
import csv
import hashlib
import json


def edit_path(csv_path):
    """<route>.edit.json beside <route>.csv: what the editor needs that the CSV does not keep."""
    return (csv_path[:-4] if csv_path.endswith('.csv') else csv_path) + '.edit.json'


def file_sha1(path):
    with open(path, 'rb') as f:
        return hashlib.sha1(f.read()).hexdigest()


def saved_plan(csv_path):
    """{name: value} of the route plan <route>.edit.json keeps for this CSV. Empty when there is
    none (routes saved before 2026-12-18) or the CSV was changed after it was saved."""
    return saved_route(csv_path)[0]


def saved_route(csv_path):
    """(plan, closed): the route plan as saved_plan, and whether the editor saved it as a closed
    loop (None when unknown). ({}, None) when there is no .edit.json for this CSV."""
    kept = saved_edit(csv_path)
    try:
        closed = kept.get('closed')
        return ({k: float(v) for k, v in kept.get('plan', {}).items()},
                bool(closed) if closed is not None else None)
    except (ValueError, TypeError, AttributeError):
        return {}, None


def saved_edit(csv_path):
    """All <route>.edit.json keeps for this CSV (points, straight, closed, plan, ...), or {} when
    there is none or the CSV was changed after it was saved."""
    try:
        with open(edit_path(csv_path)) as f:
            kept = json.load(f)
        return kept if isinstance(kept, dict) and kept.get('csv_sha1') == file_sha1(csv_path) else {}
    except (OSError, ValueError, TypeError, AttributeError):
        return {}


def route_top_speed(csv_path):
    """Highest planned speed in the route CSV [m/s], or None when it cannot be read."""
    try:
        with open(csv_path, newline='') as f:
            speeds = [float(row['speed']) for row in csv.DictReader(f) if row.get('speed')]
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return max(speeds) if speeds else None
