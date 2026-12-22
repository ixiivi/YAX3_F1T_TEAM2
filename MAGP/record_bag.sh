#!/bin/bash
# Record a drive for offline work (Cartographer mapping, localisation tests, MPPI model data,
# camera ground truth). usage: ~/MAGP/MAGP/record_bag.sh [name]   -> ~/MAGP/MAGP/bags/<name>
# Stop with Ctrl+C.
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
source /opt/ros/humble/setup.bash
NAME=${1:-drive_$(date +%m%d_%H%M%S)}
DIR=$HOME/MAGP/MAGP/bags
mkdir -p "$DIR"
exec ros2 bag record -o "$DIR/$NAME" /scan /odom /tf /tf_static /sensors/imu/raw /sensors/core \
  /drive /amcl_pose /initialpose /tracked_pose /pure_pursuit/status
