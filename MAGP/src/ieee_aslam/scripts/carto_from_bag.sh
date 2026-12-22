#!/bin/bash
# Build the Cartographer map for a slam_toolbox map from the recording of the same drive, and
# align it: <maps>/carto/<map>.pbstream + <maps>/carto/<map>.yaml.
#   ros2 run ieee_aslam carto_from_bag.sh <map name> <bag> [<bag> ...]
# Several bags (the panel records one segment per map save) are played one after another.
# Maps folder: $MAPS_DIR, default ~/MAGP/MAGP/maps.
# Runs on its own ROS domain (88, this machine only), so the replayed /scan and /odom never reach
# the car's live nodes; the car can keep running while this works (it takes about as long as
# the drive).
set -e
NAME=${1:?usage: carto_from_bag.sh <map name> <bag> [<bag> ...]}
shift
SEGS=("$@")
[ ${#SEGS[@]} -gt 0 ] || { echo "no bag given"; exit 1; }
MAPS=${MAPS_DIR:-$HOME/MAGP/MAGP/maps}
RATE=${CARTO_BAG_RATE:-1.0}
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
[ -f "$MAPS/$NAME.yaml" ] || { echo "no map $MAPS/$NAME.yaml"; exit 1; }
# a recorder just told to stop writes metadata.yaml when it closes: wait for that
for s in "${SEGS[@]}"; do
  for _ in $(seq 60); do [ -f "$s/metadata.yaml" ] && break; sleep 0.5; done
  [ -f "$s/metadata.yaml" ] || { echo "$s is not a finished recording"; exit 1; }
done
mkdir -p "$MAPS/carto"
LOG=$(mktemp -d)
echo "Cartographer from ${#SEGS[@]} recording(s): ${SEGS[*]}"
# own process group, so the cleanup reaches Cartographer itself (a background job of a
# non-interactive shell ignores SIGINT, and the nodes inherit that)
setsid ros2 launch ieee_aslam carto_mapping_launch.py from_bag:=true use_sim_time:=true > "$LOG/carto.log" 2>&1 &
LPID=$!
stop_all() {
  kill -TERM -- -$LPID 2>/dev/null || true
  for _ in $(seq 20); do kill -0 -- -$LPID 2>/dev/null || break; sleep 0.25; done
  kill -KILL -- -$LPID 2>/dev/null || true
  rm -rf "$LOG"
}
trap stop_all EXIT
for _ in $(seq 40); do ros2 service list 2>/dev/null | grep -q /write_state && break; sleep 0.5; done
for s in "${SEGS[@]}"; do
  echo "playing $s"
  ros2 bag play "$s" --clock -r "$RATE" --topics /scan /odom /tf_static > "$LOG/play.log" 2>&1
done
sleep 2
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" > /dev/null
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$MAPS/carto/$NAME.pbstream', include_unfinished_submaps: true}" | grep -q "code=0" \
  || { echo "write_state failed"; tail -20 "$LOG/carto.log"; exit 1; }
echo "saved $MAPS/carto/$NAME.pbstream"
ros2 run ieee_aslam align_map "$MAPS/$NAME.yaml" "$MAPS/carto/$NAME.pbstream" 2>&1 | grep -v -i numpy
