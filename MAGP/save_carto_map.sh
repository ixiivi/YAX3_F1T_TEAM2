#!/bin/bash
# Save the running Cartographer map (carto_mapping_launch.py) as ~/MAGP/MAGP/maps/<name>.pbstream
# and, given the slam_toolbox map the routes are drawn on, align it to that map.
# usage: ~/MAGP/MAGP/save_carto_map.sh <name> [slam_toolbox map name]
#   e.g. save_carto_map.sh DLAB_carto DLAB   -> maps/DLAB_carto.pbstream, maps/DLAB.carto.yaml
set -e
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
source /opt/ros/humble/setup.bash
source "$HOME/MAGP/MAGP/install/setup.bash"
NAME=${1:?usage: save_carto_map.sh <name> [map name]}
DIR=${MAPS_DIR:-$HOME/MAGP/MAGP/maps}
mkdir -p "$DIR"
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" > /dev/null
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$DIR/$NAME.pbstream', include_unfinished_submaps: true}" | grep -q "code=0" \
  || { echo "write_state failed"; exit 1; }
echo "saved: $DIR/$NAME.pbstream"
if [ -n "$2" ]; then
  ros2 run ieee_aslam align_map "$DIR/$2.yaml" "$DIR/$NAME.pbstream"
else
  echo "align later: ros2 run ieee_aslam align_map $DIR/<map>.yaml $DIR/$NAME.pbstream"
fi
