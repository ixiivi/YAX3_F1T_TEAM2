#!/bin/bash
# Save the running Cartographer map (carto_mapping_launch.py, live on the car) for a slam_toolbox
# map and align it to that map: maps/carto/<map>.pbstream + maps/carto/<map>.yaml.
# usage: ~/MAGP/MAGP/save_carto_map.sh <slam_toolbox map name>
# (The control panel does this by itself from its SLAM recording; this is the manual way.)
set -e
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
source /opt/ros/humble/setup.bash
source "$HOME/MAGP/MAGP/install/setup.bash"
NAME=${1:?usage: save_carto_map.sh <map name>}
DIR=${MAPS_DIR:-$HOME/MAGP/MAGP/maps}
[ -f "$DIR/$NAME.yaml" ] || { echo "no map $DIR/$NAME.yaml"; exit 1; }
mkdir -p "$DIR/carto"
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" > /dev/null
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$DIR/carto/$NAME.pbstream', include_unfinished_submaps: true}" | grep -q "code=0" \
  || { echo "write_state failed"; exit 1; }
echo "saved: $DIR/carto/$NAME.pbstream"
ros2 run ieee_aslam align_map "$DIR/$NAME.yaml" "$DIR/carto/$NAME.pbstream"
