# 6. Offline development

Most of the work on this project happens away from the robot: change the code, run the unit tests, replay
recorded runs through the changed code, compare report cards, and only then take it to the robot.

## 6.1 Setting up a computer

**Level 1, any OS (tests and the simulators).** Python 3 with NumPy (and PyYAML for some tools):

```bash
git clone https://github.com/RV37765/HuskyResearch.git
pip install numpy pyyaml
cd HuskyResearch/src/husky_custom_sim/scripts && python3 test_row_line_fit.py
```

**Level 2, bag sweeps without ROS (any OS).** `pip install rosbags` lets `tools/analysis/report_sweeps.py`
read rosbags directly, even on Windows.

**Level 3, ROS Noetic (bag replay and the bag tools).** Ubuntu 20.04, natively or in WSL2 on Windows:

```bash
# ROS Noetic: follow wiki.ros.org/noetic/Installation/Ubuntu (ros-noetic-desktop-full), then
sudo apt install python3-catkin-tools python3-rosdep ros-noetic-velodyne-pointcloud \
                 ros-noetic-husky-simulator ros-noetic-husky-navigation
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/RV37765/HuskyResearch.git
cd ~/catkin_ws && catkin_make
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
```

The clone puts the package at `~/catkin_ws/src/HuskyResearch/src/husky_custom_sim`; catkin finds it there.
WSL tips: Windows files are under `/mnt/c/...`; WSL2 cannot reach the robot's network, so use Windows for
`ssh` / `scp`.

## 6.2 Unit tests

From `src/husky_custom_sim/scripts`, plain Python, no ROS:

| Test | Checks | Covers |
|---|---|---|
| `python3 test_row_line_fit.py` | 40 | Clean and off-center corridors, gaps, outliers, row end, one-sided fallback, sparse-row splits, yaw invariance, sign conventions, travel baseline, ground plane on slopes, openings, the DBSCAN option, compute cost |
| `python3 test_row_follower_v3.py` | 32 | Every state transition, steering law and saturation, blind decay, baseline gate, drift correction, obstacle gate |
| `python3 test_row_confidence.py` | | The superseded Spring/early-Fall confidence gate (legacy) |

Add a test with every change; the tests caught sign and frame errors that a robot aligned with the rows
would never show.

## 6.3 Replaying a recorded run

`replay_bag_log.py` runs a bag through the same modules as the live node and writes one CSV row per scan:

```bash
python3 replay_bag_log.py run.bag run.csv --drift-correct           # match the run's settings
python3 replay_bag_log.py run.bag run.csv --env field
python3 replay_bag_log.py run.bag run.csv --k-lateral 0.6 --k-heading 0.6 --max-angular 0.15
python3 replay_bag_log.py run.bag run.csv --override max_cluster_y_spread=0.18   # any detector key
python3 report_card.py run.csv
```

| Option | Use |
|---|---|
| `--drift-correct` | Apply the gyro drift correction (needed for runs recorded with the default `drift_correct:=true`) |
| `--env hallway \| field` | Configuration overlay |
| `--k-lateral`, `--k-heading`, `--max-angular` | Steering gains the run used |
| `--row-half-width`, `--roi-y-abs-max`, `--override KEY=VALUE` | Detector settings |
| `--stall-reset-sec` | Detector reset after a scan gap (default 1.0) |

Useful CSV columns: `state`, `state_changed`, `left_valid` / `right_valid` (with `_inlier_frac`, `_n`,
`_dir_deg`), `cross_track_m`, `heading_error_rad`, `estimated_one_sided`, `cmd_linear` / `cmd_angular` (what the
robot commanded) vs `replay_angular` (what the replay computes: they match when the settings match),
`cloud_dt_sec` (scan gaps), `pose_age_sec`, `clusters`, `n_canopy`, `path_points` / `obstacle_blocked`,
`open_<side>_m/from/to` and `<side>_end_x` (openings and where each row's points stop), `drift_rate`.

Because the replay is deterministic, it doubles as an experiment bench: change a parameter or the code and
see what the robot would have done on the identical scans.

## 6.4 Analysis tools and simulators

`tools/analysis/` holds twelve tools; its [README](../tools/analysis/README.md) lists what each answers.
The most useful:

| Goal | Tool |
|---|---|
| Robustness to fewer points and plant-like scatter (no ROS) | `report_sweeps.py` |
| Is the detector biased? Compare to an odometry-free wall fit | `pointfit_bias.py`, `drift_ab.py` |
| What else happened in a run (joystick, gaps, other nodes, yaw rates) | `bag_diag.py` |
| Does the obstacle stop work / do rows trip it? | `inject_person.py`, `obstacle_survey.py` |
| Does it fit in the 101 ms budget? | `profile_proc.py` |
| Will the field ground plane work on real data? | `ground_real.py` |
| Gains, crop rows, surrogate rows in closed-loop simulation | `gain_sweep_sim.py`, `field_sim.py`, `surrogate_sim.py` |

## 6.5 Gazebo simulation (Spring 2026 stack)

The Gazebo worlds (`crop_row.world`, `hallway_test.world`) and their launch files belong to the Spring
SLAM / move_base work and still run (`export HUSKY_VELODYNE_ENABLED=1` before launching). The Fall pipeline
was developed against real recordings and the closed-loop simulators above instead, which exercise the
actual detector and state machine with controllable plant geometry.

## 6.6 Conventions

- **Frames and signs:** points in `base_link` (x forward, y left); `x_t` and `h_e` positive to the left.
- **Keep the core ROS-free:** `row_line_fit.py`, `row_follower_state.py`, `safety.py`, `odom_drift.py`,
  `frame_utils.py` must not import rospy, so tests, replay and tools keep working everywhere.
- **Determinism:** seeded random sampling and all-pairs RANSAC; a replay must reproduce the live run.
- **Configuration:** environment values go in an overlay (`row_line_fit_<env>.yaml`), never into the base file.
- **Data:** bags never go into git; list them in the [data manifest](11_data_manifest.md).
- **Workflow:** unit test → replay on recorded bags → report card comparison → robot.
