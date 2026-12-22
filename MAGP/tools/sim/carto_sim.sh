#!/bin/bash
# Isolated Cartographer check on the fake car.
#   bash carto_sim.sh map  <map name> <route index> [seconds]   record a drive, build a .pbstream from
#                                                              it, align it to the map (sim copy)
#   bash carto_sim.sh loc  <map name> <route index> [seconds] [carto|amcl] [speed]
#                                                              localise while pure_pursuit drives,
#                                                              error against the true pose
# Extra pure_pursuit args: PP_ARGS='-p drift_fix_enabled:=false'
# Odometry error for "loc": ODOM_SCALE=1.03 ODOM_YAW_BIAS=1.5 bash carto_sim.sh loc ...
# Everything goes to ~/.cache/magp_sim/carto/ (the map is copied there; maps/ is not touched).
S=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$S/../.." && pwd)                       # the MAGP workspace this script lives in
D=$HOME/.cache/magp_sim/carto; mkdir -p $D; cd $D
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash; source ~/MAGP/MAGP/install/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
[ "$ROS_DOMAIN_ID" = 87 ] && [ "$ROS_LOCALHOST_ONLY" = 1 ] || exit 1
MODE=$1 MAPN=$2 K=$3 DUR=${4:-30} LOC=${5:-carto} V=${6:-3.0}
SRC=$HOME/MAGP/MAGP/maps/$MAPN.yaml; W=$HOME/MAGP/MAGP/waypoints/${MAPN}_wp.csv
# sim copy of the map, so align_map writes its .carto.yaml here
python3 - "$SRC" "$D" <<'PY'
import os, shutil, sys, yaml
src, d = sys.argv[1], sys.argv[2]
m = yaml.safe_load(open(src)); img = os.path.join(os.path.dirname(src), m['image'])
shutil.copy(img, d); m['image'] = os.path.basename(img)
yaml.safe_dump(m, open(os.path.join(d, os.path.basename(src)), 'w'))
PY
M=$D/$MAPN.yaml
read SX SY SYAW < <(python3 -c "
import csv,math; p=[(float(r['x']),float(r['y'])) for r in csv.DictReader(open('$W'))]; k=$K
print(p[k][0],p[k][1],math.atan2(p[k+3][1]-p[k][1],p[k+3][0]-p[k][0]))")
cleanup() { pkill -INT -f "ros2 bag" 2>/dev/null; pkill -f "fake_car.py" 2>/dev/null; sleep 1; }
trap cleanup EXIT

if [ "$MODE" = map ]; then
  rm -rf bag_$MAPN
  (timeout $((DUR+8)) ros2 run tf2_ros static_transform_publisher --x 0.267 --frame-id base_link --child-frame-id laser > st.log 2>&1 &)
  (python3 "$S/fake_car.py" $SRC $SX $SY $SYAW $((DUR+8)) > car.log 2>&1 &)
  sleep 2
  (timeout -s INT $((DUR+4)) ros2 bag record -o bag_$MAPN /scan /odom /tf_static > rec.log 2>&1 &)
  sleep 1
  timeout -s INT $DUR ros2 run waypoint_nav pure_pursuit --ros-args -p waypoint_file:=$W \
    -p map_yaml:=$SRC -p autostart:=true -p max_speed:=2.5 -p run_log_dir:=$D/pp_map > pp_map.log 2>&1
  sleep 6
  echo "recorded: $(ros2 bag info bag_$MAPN | grep -E 'Duration|Messages' | tr -s ' ' | tr '\n' ' ')"
  # offline mapping: play only /scan, /odom, /tf_static
  (timeout -s INT $((DUR+40)) ros2 launch ieee_aslam carto_mapping_launch.py from_bag:=true use_sim_time:=true > cmap.log 2>&1 &)
  sleep 4
  ros2 bag play bag_$MAPN --clock --topics /scan /odom /tf_static > play.log 2>&1
  sleep 3
  ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" > /dev/null
  ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
    "{filename: '$D/${MAPN}_carto.pbstream', include_unfinished_submaps: true}" | grep -o "code=[0-9]*"
  pkill -INT -f carto_mapping_launch; sleep 2
  ls -la $D/${MAPN}_carto.pbstream
  ros2 run ieee_aslam align_map $M $D/${MAPN}_carto.pbstream
  echo "expected (start pose): x $SX y $SY yaw $(python3 -c "import math;print(round(math.degrees($SYAW),2))") deg"
  exit 0
fi

# --- loc: localise while driving -------------------------------------------------------------
[ "$LOC" = none ] || export NO_MAP_TF=1      # none: the fake car's perfect map -> odom (measurement floor)
TAG=${LOC}_${MAPN}_${K}_v${V}_s${ODOM_SCALE:-1}_b${ODOM_YAW_BIAS:-0}
(timeout $((DUR+12)) ros2 run tf2_ros static_transform_publisher --x 0.267 --frame-id base_link --child-frame-id laser > st.log 2>&1 &)
(python3 "$S/fake_car.py" $SRC $SX $SY $SYAW $((DUR+12)) > car.log 2>&1 &)
if [ "$LOC" = carto ]; then
  (timeout -s INT $((DUR+10)) ros2 launch ieee_aslam active_slam_launch.py map:=$M auto:=false x:=$SX y:=$SY yaw:=$SYAW > loc_$TAG.log 2>&1 &)
elif [ "$LOC" = amcl ]; then
  (timeout -s INT $((DUR+10)) ros2 launch waypoint_nav localize_launch.py map:=$M amcl:=light auto:=false x:=$SX y:=$SY yaw:=$SYAW > loc_$TAG.log 2>&1 &)
fi
python3 - $((DUR+6)) $TAG > err_$TAG.txt <<'PY' &
import math, sys, time, rclpy
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = rclpy.create_node('carto_err'); b = Buffer(); TransformListener(b, n)
errs = []; t0 = time.time(); end = t0 + float(sys.argv[1]); ts = open(f'err_{sys.argv[2]}.csv', 'w')
def on_gt(m):
    if time.time() - t0 < 12: return          # start-up and global localisation
    try: tr = b.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
    except Exception: return
    yaw = math.atan2(2*tr.rotation.w*tr.rotation.z, 1-2*tr.rotation.z**2)
    gy = math.atan2(2*m.pose.orientation.w*m.pose.orientation.z, 1-2*m.pose.orientation.z**2)
    errs.append((math.hypot(tr.translation.x-m.pose.position.x, tr.translation.y-m.pose.position.y),
                 abs(math.degrees((yaw-gy+math.pi) % (2*math.pi) - math.pi))))
    ex, ey = tr.translation.x-m.pose.position.x, tr.translation.y-m.pose.position.y
    along, lat = ex*math.cos(gy)+ey*math.sin(gy), -ex*math.sin(gy)+ey*math.cos(gy)
    dyaw = math.degrees((yaw-gy+math.pi) % (2*math.pi) - math.pi)
    ts.write(f"{time.time()-t0:.2f},{errs[-1][0]:.3f},{errs[-1][1]:.2f},{m.pose.position.x:.2f},{m.pose.position.y:.2f},{along:.3f},{lat:.3f},{dyaw:.2f}\n")
n.create_subscription(PoseStamped, '/sim/ground_truth', on_gt, 50)
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
import numpy as np
if not errs: print(sys.argv[2], 'no samples'); sys.exit()
e = np.array(errs)
print(f"{sys.argv[2]}: {len(e)} samples | pos cm mean {e[:,0].mean()*100:.1f} p95 {np.percentile(e[:,0],95)*100:.1f} "
      f"max {e[:,0].max()*100:.1f} | yaw deg mean {e[:,1].mean():.2f} p95 {np.percentile(e[:,1],95):.2f} max {e[:,1].max():.2f}")
PY
sleep 8
timeout -s INT $DUR ros2 run waypoint_nav pure_pursuit --ros-args -p waypoint_file:=$W -p map_yaml:=$SRC \
  -p autostart:=true -p max_speed:=$V -p run_log_dir:=$D/pp_$TAG $PP_ARGS > pp_$TAG.log 2>&1
wait
cat err_$TAG.txt
f=$(ls $D/pp_$TAG/*.csv 2>/dev/null | tail -1)
[ -n "$f" ] && python3 - $f <<'PY'
import csv, sys, collections
rows = list(csv.DictReader(open(sys.argv[1])))
c = collections.Counter(r['mode'] for r in rows)
print(f"  pure_pursuit modes(s) { {k: round(v*.1, 1) for k, v in c.items()} }; last: {rows[-1]['status'][:50]}")
PY
grep -E "restarting|localising as|failed|Error|error" loc_$TAG.log | head -5
