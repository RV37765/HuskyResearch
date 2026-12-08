# 9. Known issues

Behaviors of the current system that a new user should know about: what each looks like, how to work
with it today, and which recorded runs show it, so it can be reproduced offline.

| Issue | What you will see | Working with it today | Runs that show it |
|---|---|---|---|
| **Coincident gaps end the row early** | Where both rows have a gap at the same place, both lines drop out together; after 1.5 s of creeping (~8 cm) the robot declares ROW_END and stops. A safe stop, but early. | Start runs past such spots, or restart the node after the stop. The replay CSV's `open_<side>_*` and `<side>_end_x` columns show where each row stops and resumes. | 2026-11-12 run B4 (side hallway); runs B1–B3 and B5 are true row ends for comparison |
| **Sparse end of a row** | With one object left per side, the buffered centroids bunch up and the fitted direction becomes arbitrary while still counted as valid; the heading swings 8–13° in the last ~0.5 m. Seen in simulation. | Expect it at the end of sparse surrogate rows (cones, trash cans). | `tools/analysis/surrogate_sim.py`, `field_sim.py` |
| **LiDAR link drops** | The LiDAR's Ethernet link (`enp1s0`, bridged into `br0`) drops in bursts of three about every 13.7 min, losing ~39 s of scans. The robot stops, then follows again 1.4 s after scans return. | `bash lidar_link_diag.sh` shows when the next burst is due; start runs right after one. Suspected causes: Energy-Efficient Ethernet on `enp1s0` (`ethtool --show-eee enp1s0`) and the bridge's forward delay. | 2026-11-03 fountain run; 2026-11-12 run B4 |
| **Replay drift flag** | The launch file corrects gyro drift by default, but `replay_bag_log.py` applies the correction only with `--drift-correct`; without the flag, a replay will not match a default run. | Pass `--drift-correct` for every run recorded with drift correction on (marked in the [data manifest](11_data_manifest.md)). | Any run with drift correction on |
| **Centering is the detector's estimate** | Report-card centering numbers are what the detector believed, not independent measurements. | For real accuracy, hold the robot with the pause topic and tape-measure the offset to both rows; the report card's PAUSES section lists the detector's values at each stop. | — |
| **Small heading residual** | After drift correction, the line fit and an odometry-free wall fit differ by +0.2° to +0.6° in heading. | No action needed indoors (a sub-centimetre effect). | 2026-11-03 and 2026-11-06 runs, with `pointfit_bias.py` |
| **Obstacle box in narrow rows** | In 36-in rows the box edge (±0.435 m) sits ~2 cm inside the plant lines, so leaves in the furrow can trigger stops. | Adjust `obstacle/half_width` and `obstacle/min_points` for the crop stage ([Configuration](07_configuration.md)). | Not yet run in crops |

Not part of the current system: turning into the next row (ROW_END is terminal; restart the node to drive
again), an interface to the weeding arm, and testing in real crop rows. All hardware testing so far is
indoors.
