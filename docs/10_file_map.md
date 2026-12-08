# 10. File map

Status labels: **current** (the Fall 2026 pipeline), **tool** (run by hand), **test**, **legacy** (Spring 2026
or superseded; kept for history), **sim** (Gazebo simulation).

## `src/husky_custom_sim/scripts/`

| File | Status | What it is |
|---|---|---|
| `row_follower_v3.py` | current | The ROS node: perception, state machine, steering, safety, `/cmd_vel` |
| `row_line_fit.py` | current | The detector (`RowLineFit`): slice, k-means, shape checks, centroids, RANSAC, center line, openings |
| `row_follower_state.py` | current | State machine, steering law, travel-baseline gate |
| `safety.py` | current | Forward obstacle box with debounced hold / release |
| `odom_drift.py` | current | Gyro drift correction (`YawDriftCorrector`) |
| `frame_utils.py` | current | Cloud reading, static TF chain, point transforms |
| `replay_bag_log.py` | tool | Replays a bag through the identical pipeline to a per-scan CSV |
| `report_card.py` | tool | One-screen summary of a replay CSV |
| `measure_corridor.py` | tool | Read-only measurement of row spacing, offset and mounting from live scans |
| `lidar_link_diag.sh` | tool | Read-only timing of the LiDAR link drops |
| `row_line_fit_node.py` | tool | Read-only ROS wrapper that publishes the detector's output for visualization |
| `analyze_path.py` | tool (legacy) | Planned vs actual path analysis for the Spring navigation trials |
| `test_row_line_fit.py` | test | 40 checks on the detector |
| `test_row_follower_v3.py` | test | 32 checks on states, steering, safety and drift correction |
| `test_row_confidence.py` | test (legacy) | Checks for `row_confidence.py` |
| `row_confidence.py` | legacy | Early-Fall confidence gate (eigenvalue linearity score), superseded by `row_line_fit.py` |
| `row_follower_v2.py` | legacy | Follower on the confidence gate and 2D scan |
| `row_follower.py` | legacy | Spring left/right wall-distance centering follower |
| `row_follower_scaffold.py` | legacy | Teaching scaffold for the Spring follower |
| `scan_relay.py` | legacy | Fixes the VLP-16 `/scan` header for slam_toolbox (Spring) |
| `navigate.py`, `run.py` | legacy | Spring waypoint navigation helpers |

## `src/husky_custom_sim/launch/`

| File | Status | What it starts |
|---|---|---|
| `row_follower_v3.launch` | current | The row follower with its configuration layers |
| `husky_real_slam.launch`, `husky_real_nav.launch`, `husky_real_nav_slam_test.launch` | legacy | Spring SLAM mapping and map-based navigation on the robot |
| `husky_real_explore.launch`, `husky_real_row_map.launch` | legacy | Spring exploration and row mapping on the robot |
| `husky_slam.launch`, `husky_crop_slam.launch`, `husky_auto_slam.launch`, `husky_navigation.launch`, `husky_crop_nav.launch`, `husky_slam_nav.launch` | sim / legacy | Gazebo SLAM and navigation workflows |
| `husky_gazebo_obstacle_avoidance.launch`, `husky_hallway_viz.launch`, `husky_python.launch`, `husky_rviz.launch` | sim | Gazebo worlds and RViz |

## `src/husky_custom_sim/config/`

| File | Status | What it holds |
|---|---|---|
| `row_line_fit.yaml` | current | Shared detector base values |
| `row_line_fit_hallway.yaml` | current | Hallway overlay (`env:=hallway`) |
| `row_line_fit_field.yaml` | current | Field overlay (`env:=field`), drafted and offline-tested |
| `row_confidence.yaml` | legacy | Settings for `row_confidence.py` |
| `slam_toolbox_*.yaml`, `costmap_*.yaml`, `global_costmap.yaml`, `local_costmap.yaml`, `explore_global_costmap.yaml`, `move_base_params.yaml`, `localization.yaml` | legacy | Spring SLAM, costmaps, move_base, AMCL |
| `nav_view.rviz`, `slam_view.rviz` | legacy | RViz layouts |

## Other folders

| Path | Status | What it is |
|---|---|---|
| `src/husky_custom_sim/maps/` | legacy | Spring maps (hallway and crop world, slam_toolbox pose graphs) |
| `src/husky_custom_sim/*.world` | sim | Gazebo worlds: `crop_row.world`, `hallway_test.world` |
| `src/obstacle_avoidance/` | legacy | Spring C++ obstacle-avoidance node and PS4 pipeline launch files |
| `tools/analysis/` | tool | Offline analysis and simulators ([README](../tools/analysis/README.md)) |
| `tools/robot/collect_robot_config.sh` | tool | Read-only capture of the robot's own setup into one tarball |
| `docs/` | | This documentation; `docs/diagrams/make_diagrams.py` regenerates the drawn diagrams |
| `docs/reports/` | | Fall 2026 final report (PDF) |
| `docs/archive/spring-2026/` | legacy | Spring notes, with a corrections README |
| `data/`, `results/` | legacy | Spring navigation trials: odometry logs, plans, raw logs, plots |
| `generate_plots.py`, `navigate_aisle.py`, `pose.py`, `run.py`, `station.py`, `visual.py`, `repeat.sh`, `waypoints.json`, `Case_logs.txt`, `Launch_setup.txt`, `frames.gv` | legacy | Spring navigation scripts, waypoints, notes and a TF graph |
| `.catkin_workspace`, `src/CMakeLists.txt` | | Lets the repository root be built as a catkin workspace |

## Not in the repository

| What | Where |
|---|---|
| Recorded runs (rosbags, ~4 GB) | See the [data manifest](11_data_manifest.md) |
| Robot system configuration | `/etc/ros` on the robot; captured by `tools/robot/collect_robot_config.sh` |
| Credentials | From the lab |
