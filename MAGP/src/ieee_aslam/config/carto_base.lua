-- Shared Cartographer settings for our car (Hokuyo on /scan, VESC /odom with IMU yaw).
-- Based on the ForzaETH race stack (ros2-humble, stack_master/config/slam/base.lua).
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "odom",        -- vesc_to_odom already publishes odom -> base_link
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_pose_extrapolator = true,    -- carry the pose to "now" with odometry (false lagged ~1 scan: 17 cm at 3 m/s in the sim)
  use_odometry = true,             -- /odom: wheel speed + IMU yaw (vesc.yaml use_imu_for_yaw)
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.05,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 20e-3,      -- map -> odom at 50 Hz
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
  publish_to_tf = true,
  publish_tracked_pose = true,          -- /tracked_pose, carto_bridge turns it into /amcl_pose
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 3

TRAJECTORY_BUILDER_2D.use_imu_data = false   -- the IMU already enters through /odom
TRAJECTORY_BUILDER_2D.min_range = 0.1
TRAJECTORY_BUILDER_2D.max_range = 15.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 100
-- trust the scan more than the odometry prior (ForzaETH: 0.2x the defaults)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight =
    0.2 * TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight =
    0.2 * TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight

POSE_GRAPH.optimize_every_n_nodes = 20
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 0
POSE_GRAPH.optimization_problem.odometry_translation_weight = 0
