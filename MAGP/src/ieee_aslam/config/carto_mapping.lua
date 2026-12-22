-- Live mapping on the car (vesc_to_odom publishes odom -> base_link, so Cartographer only adds
-- map -> odom). Save with save_carto_map.sh.
include "carto_base.lua"
return options
