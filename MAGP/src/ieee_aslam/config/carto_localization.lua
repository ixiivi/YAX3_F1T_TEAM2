-- Pure localization on a saved .pbstream (ForzaETH stack_master/config/slam/loc.lua).
-- Cartographer's map frame is "carto_map"; the launch file puts it under our "map" frame with the
-- transform align_map found, so routes drawn on the slam_toolbox map stay valid.
include "carto_base.lua"
options.map_frame = "carto_map"

MAP_BUILDER.num_background_threads = 3
TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 5,
}
TRAJECTORY_BUILDER_2D.min_range = 0.05
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 80
POSE_GRAPH.optimize_every_n_nodes = 5
POSE_GRAPH.global_sampling_ratio = 0.05
POSE_GRAPH.constraint_builder.sampling_ratio = 0.05
return options
