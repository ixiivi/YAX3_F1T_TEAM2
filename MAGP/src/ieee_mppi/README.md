# ieee_mppi — MPPI drive controller (IEEE 2027, branch ieee/mppi)

Replaces `waypoint_nav pure_pursuit` (same inputs/outputs); MAGP's pure pursuit stays the fallback.

- `ieee_mppi/mppi_core.py`: MPPI without ROS (PyTorch tensors, `device='cuda'` on the Jetson GPU).
  Costs: route distance, CSV speed, wall distance/crash, steering smoothness (weights in `MPPIParams`).
- `ieee_mppi/mppi_controller.py`: ROS node. Reads TF map->odom + odom->base_link and /odom,
  listens to the panel's `/pure_pursuit/command`, publishes `/drive`, `/pure_pursuit/status`,
  `/mppi/path` (RViz) and a run log in `runs/`.
- Every `MPPIParams` field is also a ROS parameter (`-p samples:=2048 -p w_track:=10.0 ...`).

## Run (only with the car lifted or on the track)
    ros2 run ieee_mppi mppi_controller --ros-args -p waypoint_file:=<route.csv> \
        -p map_yaml:=<map.yaml> -p max_speed:=3.0 -p device:=cuda -p autostart:=false

## Not there yet (skeleton)
- No AEB, obstacle avoidance or recovery. Add a safety layer (planned `ieee_safety`) first.
- No dynamic obstacles in the cost; no tyre slip in the model (kinematic bicycle).

## Test
    cd ~/MAGP/MAGP/src/ieee_mppi && python3 -m pytest -q test -s
Sim (isolated, never the real car): see `MAGP/tools/sim/README.md`.
