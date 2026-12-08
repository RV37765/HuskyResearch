# Analysis and simulation tools

Offline tools used to develop, tune and validate the row follower. Every tool imports the robot's own
modules from `src/husky_custom_sim/scripts` (`row_line_fit.py`, `row_follower_state.py`, `safety.py`,
`odom_drift.py`, `frame_utils.py`), so a result here is what the robot's code does on the same input.
Nothing in this folder runs on the robot during operation, and nothing here publishes to ROS.

## Requirements

| Group | Tools | Needs |
|---|---|---|
| Simulators | `sim_closed_loop.py`, `gain_sweep_sim.py`, `field_sim.py`, `surrogate_sim.py` | Python 3 + numpy (+ PyYAML for `gain_sweep_sim.py`). Any OS, no ROS. |
| Bag sweeps without ROS | `report_sweeps.py` | `pip install rosbags numpy pyyaml`. Any OS, Windows included. |
| Bag analysis | `pointfit_bias.py`, `drift_ab.py`, `bag_diag.py`, `inject_person.py`, `obstacle_survey.py`, `profile_proc.py`, `ground_real.py` | ROS Noetic sourced (Ubuntu 20.04 or WSL2), for the `rosbag` Python API. |

Bags are passed as arguments. Tools that have a default bag look in the folder named by the
`HUSKY_BAGS` environment variable (see `_paths.py`). The data manifest
(`docs/11_data_manifest.md`) lists every recorded run and what it is good for.

## Tools

| Tool | Question it answers | Example |
|---|---|---|
| `report_sweeps.py` | How robust is detection to fewer points and to plant-like scatter, and how often does k-means split two rows wrongly? (final report, fig. 8) | `python report_sweeps.py run1.bag --out sweeps.json` |
| `pointfit_bias.py` | Which (cross-track, heading) estimate is biased? Compares the robot's trail, the drift-corrected trail and an odometry-free wall fit. | `python3 pointfit_bias.py fountain.bag` |
| `drift_ab.py` | How much does the gyro-drift correction move the robot? Same route, correction on vs off (final report, table 5 and fig. 9). | `python3 drift_ab.py fountain.bag fountain_off.bag` |
| `bag_diag.py` | What happened in a run apart from the point clouds: joystick overrides, scan gaps, other nodes' log lines, yaw rate from gyro, wheels and EKF. | `python3 bag_diag.py run.bag` |
| `inject_person.py` | Would the obstacle stop catch a person, and how fast does it hold and release? Injects an object into recorded scans. | `python3 inject_person.py run2.bag --start 300` |
| `obstacle_survey.py` | Do walls or rows ever trip the obstacle box during normal driving? | `python3 obstacle_survey.py run1.bag run2.bag` |
| `profile_proc.py` | Does the detector fit in the 101 ms between scans? Per-stage timing. | `python3 profile_proc.py run2.bag` |
| `ground_real.py` | Does the field configuration's ground-plane fit work on real scans? | `python3 ground_real.py outdoor.bag` |
| `sim_closed_loop.py` | Does the steering law converge in a synthetic hallway? (also provides `wall_scan()` to `gain_sweep_sim.py`) | `python sim_closed_loop.py` |
| `gain_sweep_sim.py` | What do stiffer gains do to settling, overshoot and saturation? Predictions before a real gain sweep. | `python gain_sweep_sim.py` |
| `field_sim.py` | How does a configuration behave in a synthetic cotton field (young, mid-season and mature canopy, gaps, row end)? | `python field_sim.py` |
| `surrogate_sim.py` | How far apart should surrogate rows of trash cans or cones be for an outdoor test? | `python surrogate_sim.py today` |

## Notes

- Results are deterministic: random draws are seeded, so a rerun gives the same numbers.
- Output files (JSON) are written to the current folder or to the path given with `--out`.
- The simulators are stress tests of the logic and parameters. They are not a substitute for field data.
