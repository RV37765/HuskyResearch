# 2. Technical architecture

![Technical architecture](diagrams/architecture_technical.png)

## Hardware

| Component | Details |
|---|---|
| Robot | Clearpath Husky A200, differential drive, 70.1 cm wide (measured) |
| LiDAR | Velodyne VLP-16: 16 beams, ±15° vertical field of view (2° apart), 360° horizontal, ~28,800 points per scan at 9.9 Hz; mounted **upside down**, about 0.51 m above the ground |
| IMU | UM7, read by `um7_driver`; its yaw rate feeds the EKF |
| Computer | The Husky's integrated x86-64 PC: Ubuntu 20.04, ROS Noetic, hostname `cpr-a200-1051` |
| Manual control | PS4 controller over Bluetooth (`ds4drv`); hold **L1 + left stick** to drive and to override the autonomy |
| Network | Ethernet bridge `br0` (robot 192.168.131.1, VLP-16 at 192.168.131.20, LiDAR port `enp1s0`), plus campus WiFi |

## What runs at boot (Clearpath bringup)

The robot's system service starts the base robot when it powers on. Nothing in this repository is needed
for that. Relevant parts:

| Node | Publishes | Notes |
|---|---|---|
| velodyne driver + pointcloud nodelets | `/velodyne_points` (sensor_msgs/PointCloud2) | Also publishes a 2D `/scan` (used only by the Spring SLAM stack) |
| `um7_driver` | `/imu/data` | Gyro yaw rate; carries a bias of about +0.005 rad/s (see drift correction) |
| `husky_base` / `husky_velocity_controller` | `/husky_velocity_controller/odom` | Wheel odometry; executes `/husky_velocity_controller/cmd_vel` |
| `ekf_localization` (robot_localization) | `/odometry/filtered` | Fuses wheel odometry with the UM7 yaw rate (Moore and Stouch, 2016) |
| `robot_state_publisher` | `/tf`, `/tf_static` | URDF: `velodyne` frame at (0.008, 0, 0.380) m from `base_link`, roll 180° |
| `ds4drv` → `joy_node` → `teleop_twist_joy` | `/joy_teleop/cmd_vel` | Joystick commands while L1 is held |
| `twist_mux` | `/husky_velocity_controller/cmd_vel` | Joystick input priority 10, `/cmd_vel` priority 1; an input silent for 0.5 s is dropped |

The exact launch files and parameters live on the robot in `/etc/ros`. `tools/robot/collect_robot_config.sh`
captures them (read-only) together with the live ROS graph.

## The row_follower_v3 node

One ROS node does all perception and control: `src/husky_custom_sim/scripts/row_follower_v3.py`, started by
`row_follower_v3.launch`.

| Direction | Topic / parameter | Type | Purpose |
|---|---|---|---|
| in | `/velodyne_points` (`~cloud_topic`) | PointCloud2 | One callback per scan; all detection runs here |
| in | `/odometry/filtered` (`~odom_topic`) | nav_msgs/Odometry | Pose used to place centroids; drift-corrected inside the node |
| in | `/tf_static` | tf2 | Sensor → base_link transform, built once (the node does not drive without it) |
| in | `/row_follower_v3/pause` | std_msgs/Bool | `true` holds the robot hands-free; `false` resumes |
| out | `/cmd_vel` | geometry_msgs/Twist | Forward speed and turn rate, through twist_mux |
| params | `~row_line_fit/*` | | Detector settings: base YAML + environment overlay + launch overrides |
| params | `~k_lateral`, `~k_heading`, `~max_angular` | | Steering gains and turn-rate cap (0.3, 0.3, 0.08 rad/s) |
| params | `~obstacle_stop`, `~obstacle/*` | | Forward obstacle stop on/off and its box |
| params | `~drift_correct`, `~startup_hold_sec`, `~stall_reset_sec` | | Gyro drift correction (on), startup hold (4 s), detector reset after a scan gap (1 s) |

### Modules

The detection, state and safety logic are plain Python + NumPy modules **with no ROS dependency**. The
live node, the offline replay tool and the unit tests all import the same modules, so a replay reproduces
the robot's decisions exactly (live and replayed turn rates agreed to 0.0009 rad/s).

| Module | Responsibility | Key functions |
|---|---|---|
| `frame_utils.py` | Read clouds, build the static TF chain, transform points | `cloud_xyz`, `chain_to_target`, `rigid_from_transform_msg`, `apply_rigid` |
| `row_line_fit.py` | The detector: slice, two-row clustering, shape checks, centroid buffers, RANSAC fits, center line, opening measurement | `RowLineFit.update`, `fit_lines`, `centerline_error`, `any_valid`, `both_valid`, `baseline_ok`, `side_openings` |
| `odom_drift.py` | Learns the gyro bias while parked and returns the drift-corrected pose | `YawDriftCorrector.update` |
| `row_follower_state.py` | State transitions, steering law, travel-baseline gate | `step_state`, `steering_command`, `apply_baseline_gate` |
| `safety.py` | Forward obstacle box with debounced hold / release | `points_in_path`, `ObstacleGate` |

### What happens in one callback

1. **Stall check.** If more than `stall_reset_sec` (1 s) passed since the previous scan, the detector is
   reset and the robot re-acquires the rows instead of steering on stale centroids.
2. **Transform** the cloud into `base_link` with the cached static transform.
3. **Detect:** `RowLineFit.update(points, pose)` with the drift-corrected odometry pose.
4. **Errors:** `centerline_error(pose)` gives cross-track and heading error (or nothing if no line is valid);
   `apply_baseline_gate` withholds the direction until the robot has moved 0.05 m.
5. **Steer** with `steering_command` and **step the state machine** with `step_state`.
6. **Safety:** count points in the obstacle box (`safety.py`); a hold or a pause zeroes the command.
7. **Publish** `/cmd_vel`: 0.20 m/s in FOLLOWING, 0.05 m/s in ACQUIRE and CREEPING, 0 in ROW_END.

Every second the node logs one status line; every state change is logged as it happens.

## Frames and conventions

- `base_link`: x forward, y left, z up; about 0.125 m above the floor. All detector heights are above
  `base_link` in the hallway configuration and above a fitted ground plane in the field configuration.
- The VLP-16 frame is rolled 180° (upside-down mount). Without the transform, left and right are swapped.
- Cross-track error `x_t > 0` means the robot is **left** of the center line; heading error `h_e > 0` means it
  points **left** of the row direction. The steering law `ω = −(k1·x_t + k2·h_e)` is then negative feedback on
  both terms.
- Odometry frame: `odom` (from the EKF). Centroids are stored in `odom` so they stay put while the robot moves.

## Configuration loading

`row_follower_v3.launch` loads, in order: `config/row_line_fit.yaml` (shared base),
`config/row_line_fit_<env>.yaml` (`env:=hallway`, the default, or `env:=field`), then any command-line
overrides. Plain `rosrun` loads **none** of these and the detector would silently run on code defaults, so
always start it through the launch file. Details: [Configuration reference](07_configuration.md).

## Software on the robot

| Item | Location |
|---|---|
| This repository | `~/HuskyRealWork` (a git clone, `git pull` to update) |
| Catkin workspace | `~/catkin_ws`; `~/catkin_ws/src/husky_custom_sim` is a **symlink** to `~/HuskyRealWork/src/husky_custom_sim` |
| Build | `cd ~/catkin_ws && catkin_make`, needed only after adding a package, messages or C++ code. Python, launch and config edits take effect on the next run (new scripts must be executable; git keeps the bit) |
| Recorded runs | `~/bags/<MMDD>/` by convention |
| Clearpath configuration | `/etc/ros` (bringup), robot description from the URDF |

Branches: `main` is the branch to use. The robot's clone has older local branches (`lab-1103` tracked the
Fall development branch; a local `phase-5/row-detection` holds robot-only merge commits with no unique
content). After the handoff merge, switch the robot to `main` (see [Running the robot](05_running_the_robot.md)).

## Offline path

Recorded runs go through `replay_bag_log.py` (same modules as the node) to a per-scan CSV, which
`report_card.py` summarizes on one screen. The unit tests (`test_row_line_fit.py`, `test_row_follower_v3.py`)
and the tools in `tools/analysis/` use the same modules with no ROS at all. See
[Offline development](06_offline_development.md).
