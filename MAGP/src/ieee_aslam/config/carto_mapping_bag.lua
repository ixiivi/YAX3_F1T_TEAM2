-- Mapping from a recorded bag played WITHOUT /tf (only /scan, /odom, /tf_static): Cartographer
-- then publishes the whole map -> odom -> base_link chain itself from /odom.
include "carto_base.lua"
options.provide_odom_frame = true
options.published_frame = "base_link"
return options
