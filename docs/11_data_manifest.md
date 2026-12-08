# 11. Data manifest

Recorded runs (rosbags) are too large for git (about 4.1 GB in total). They are kept outside the repository.

**Who has them:** Ryan Varghese's laptop holds every bag below in a folder `HuskyBags/<date>/`. Some runs may
also still be on the robot under `~/bags/` (`tools/robot/collect_robot_config.sh` lists them). Ask
Dr. Mahmud to arrange a copy.

All runs used the hallway configuration and gains 0.3 / 0.3 / 0.08 rad/s. Every bag contains
`/velodyne_points`, `/odometry/filtered`, `/cmd_vel` and `/tf_static`, enough for `replay_bag_log.py`; most also
carry the joystick and mux commands, `/rosout` and the pause topic.

| Date | File | Size | Drift corr. | What happened | Used for |
|---|---|---|---|---|---|
| 2026-10-28 | `run1.bag` | 515 MB | off | First clean hallway run after the October fixes (~65 s) | Robustness sweeps (scans 200–400), offline drift check (report table 6) |
| 2026-10-28 | `run2.bag` | 1.1 GB | off | 186 s, ~37 m hallway run past trash cans and a corner | Obstacle-box survey and injection, profiling, ground-plane check, offline drift check |
| 2026-11-03 | `fountain.bag` | 434 MB | off | Fountain route (route A); 38.7 s LiDAR dropout before the stall reset existed; source of the gyro-drift diagnosis | Drift check "Route A", `bag_diag.py`, `pointfit_bias.py` |
| 2026-11-03 | `fountain_*.csv` | <1 MB each | | Replay CSVs of that run with different pose sources and options (raw EKF, drift-corrected, with stall reset, with openings, wheel odometry) | Comparisons in the drift and dropout analysis |
| 2026-11-06 | `fountain.bag` | 293 MB | **on** | Route A, run B: 10.5 m, both walls 100%, 1.9 m left opening bridged | Drift A/B (`drift_ab.py`), centering A-on |
| 2026-11-06 | `fountain_off.bag` | 317 MB | off | Route A, run C: same route, same power-up, 12.1 m | Drift A/B, centering A-off |
| 2026-11-06 | `hall.bag` | 185 MB | on | Obstacle trial A1: trash can on the centerline, held 9 s at 930–1,100 points | Obstacle stop |
| 2026-11-12 | `rowend_2026-11-12-13-28-18.bag` | 16 MB | on | False start (3.6 s) | none |
| 2026-11-12 | `rowend_2026-11-12-13-28-49.bag` | 293 MB | on | Run B1: ROW_END at 6.9 m (started beside an opening: ACQUIRE 15.1 s) | Row-end session, centering |
| 2026-11-12 | `rowend_2026-11-12-13-31-39.bag` | 214 MB | on | Run B2: ROW_END at 6.2 m | Row-end session, centering |
| 2026-11-12 | `rowend_2026-11-12-13-34-41.bag` | 241 MB | on | Run B3: ROW_END at 6.3 m | Row-end session, centering |
| 2026-11-12 | `rowend_2026-11-12-13-40-52.bag` | 286 MB | on | Run B4, side hallway: early stop at a coincident gap (4.1 m) and recovery from a 37.9 s LiDAR dropout | Coincident-gap test case, dropout recovery |
| 2026-11-12 | `rowend_2026-11-12-13-45-32.bag` | 199 MB | on | Run B5: ROW_END at 5.5 m (report figure 10) | Row-end session, centering, first replay exercise |

Replay with `--drift-correct` for the runs marked **on**. Example:

```bash
python3 replay_bag_log.py rowend_2026-11-12-13-45-32.bag b5.csv --drift-correct
python3 report_card.py b5.csv
```

## Recording new runs

Use the recorder command in [Running the robot](05_running_the_robot.md#54-a-run) (it adds `/imu/data` and the
wheel odometry, which `bag_diag.py` uses), keep `/tf_static`, and add a row to this table with the date, file,
configuration, drift setting, what happened and what the run is good for.
