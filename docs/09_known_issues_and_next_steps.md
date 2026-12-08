# 9. Known issues and next steps

## 9.1 Known issues

| # | Issue | Impact | Suggested approach | Test data |
|---|---|---|---|---|
| 1 | **Coincident gaps end the row early.** When both rows have a gap at the same place, both lines are lost together, CREEPING lasts 1.5 s (~8 cm), and ROW_END follows. | Safe stop, but mid-row in a field with plants missing from both rows at once | Look ahead when both lines are lost: keep creeping if canopy points resume **in line with the lost rows** within a few metres; declare ROW_END only if nothing resumes. Do not count a cross wall or the headland ahead as "resuming". `side_openings()` and the `open_<side>_*` / `<side>_end_x` CSV columns already measure where rows stop and resume. | 2026-11-12: run B4 (coincident gap) must continue; runs B1–B3, B5 (true ends at a T-junction) must still stop |
| 2 | **Sparse end of row.** With one object left per side, the buffered centroids form a blob; RANSAC's direction is arbitrary but still passes as valid. | Heading swings 8–13° in the last ~0.5 m (seen in simulation) | Require the inliers to span a minimum length along the fitted line before it counts as valid | `tools/analysis/surrogate_sim.py`, `field_sim.py` |
| 3 | **LiDAR link drops.** The LiDAR port (`enp1s0`, bridged into `br0`) drops its link in bursts of three every ~13.7 min, costing ~39 s of scans. | The robot stops safely and recovers, but loses run time | Suspects: Energy-Efficient Ethernet on `enp1s0` (`ethtool --show-eee enp1s0`) and the bridge's spanning-tree forward delay (`/sys/class/net/br0/bridge/`). Change one at a time, then confirm with `lidar_link_diag.sh` over two periods. | `lidar_link_diag.sh` output; 2026-11-03 and 2026-11-12 bags |
| 4 | **Replay drift flag.** The launch file corrects gyro drift by default, but `replay_bag_log.py` applies it only with `--drift-correct`. | A replay without the flag disagrees with a default run | Pass `--drift-correct` (documented everywhere), or flip the replay default to match the launch file and add `--no-drift-correct` for older bags | Any bag from 2026-11-12 on |
| 5 | **No independent ground truth for centering.** Report-card centering is the detector's own estimate; only the drift study used an odometry-free wall fit. | Accuracy claims need a reference | Use the pause topic to hold the robot and take tape-measure offsets to both rows at each stop; the report card lines them up (PAUSES section) | New runs |
| 6 | **Small heading residual.** After drift correction, the line fit differs from the wall fit by +0.2° to +0.6° in heading, and showed ~70% of the heading tilt the drift model predicts. | Sub-centimetre effect indoors | A one-time extrinsic calibration of the sensor mount (yaw), checked against tape readings | 2026-11-03, 2026-11-06 bags with `pointfit_bias.py` |
| 7 | **Field obstacle box.** In 36-in rows the box edge sits ~2 cm inside the plant lines. | Leaves in the furrow may trigger stops | Tune `obstacle/half_width` and `min_points` per crop stage | First field bags with `obstacle_survey.py` |

## 9.2 Roadmap

1. **Robot housekeeping.** Switch the robot's clone to `main`, run the tests, and run
   `tools/robot/collect_robot_config.sh` once to archive the robot's setup.
2. **Coincident-gap rule (issue 1),** developed offline on the 2026-11-12 bags until B4 continues and B1–B3, B5
   still stop; add unit tests for both cases.
3. **Minimum-span check (issue 2),** tested in the simulators.
4. **Outdoor shakedown on surrogate rows.** Two lines of trash cans or cones with about 1.2 m between facing
   sides (`surrogate_sim.py` predicts behavior per layout), with `env:=field` plus overrides for the spacing,
   and tape-measure ground truth at paused stops.
5. **Cotton field tests** with `env:=field`. First measure the real spacing with `measure_corridor.py`, record
   every run, check the ground plane (`ground_real.py`) and scatter (`report_sweeps.py` on field bags), then tune
   a field overlay for the crop stage.
6. **Gain sweep in the field,** guided by the loop model (k1 = ω_n²/v, k2 = 2ζω_n) and `gain_sweep_sim.py`, to
   hold |x_t| within ~10 cm (the clearance in 36-in rows).
7. **Headland turn.** A new state after ROW_END that turns into the next row (ROW_END is terminal today).
8. **LiDAR link fix (issue 3).**
9. **Arm integration.** The arm can hold the robot through `/row_follower_v3/pause` (true while working, false
   to continue). Define the message contract early and record it in the bags.

## 9.3 A first two weeks for a new researcher

| Days | Goal | Done when |
|---|---|---|
| 1–2 | Read docs 1–4 and the final report; set up a computer (Level 1 and 3 in [Offline development](06_offline_development.md)) | Both test suites pass on your machine |
| 3 | Replay a bag | `replay_bag_log.py` + `report_card.py` on run B5 (2026-11-12) reproduce a ROW_END at ~5.5 m |
| 4 | Explore the code with the replay | Change one detector value with `--override` and explain the change in the report card |
| 5 | Run the simulators and one analysis tool | `field_sim.py` output read and understood; `report_sweeps.py` reproduces fig. 8 numbers |
| 6–7 | First robot session with an experienced operator | Hallway run recorded, replayed and report-carded on the robot |
| 8–10 | Pick issue 1 or 2 | A failing unit test that captures the issue, then a fix that passes it and the replays |
