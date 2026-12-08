# 8. Results and status

All hardware results below are from indoor hallway trials (walls stand in for crop rows) with the hallway
configuration and the default gains, October–November 2026. Full methods and discussion are in the
[final report](reports/Varghese_VIPR_Final_Report_Fall2026.pdf).

## 8.1 Summary

| Trial | n | Outcome | Key reading |
|---|---|---|---|
| Row end | 13 | 13 detected | Stopped within 0.1 m of where the walls ended; crept 1.5 s first |
| Obstacle (trash can on the centerline) | 6 | 6 stopped | About 1 m short; released about 1 s after it was removed |
| LiDAR dropout during a run | 2 | 2 safe stops | With the detector reset: following again 1.4 s after scans returned |
| One-sided gap, 1.9 m | every route A run | Bridged | Stayed in FOLLOWING throughout |
| Replay agreement | | | Live vs replayed turn rate: 0.0009 rad/s mean absolute difference |
| Compute | | | 33–43 ms per scan on the robot (101 ms between scans) |

## 8.2 Gyro drift correction (route A, same session and power-up)

![Drift correction](diagrams/drift_correction.png)

| Measure | Correction off | Correction on |
|---|---|---|
| Gyro bias learned while parked (rad/s) | 0.0050 | 0.0047 |
| Odometry heading change, driving straight | +16.2° over 12.1 m | −0.2° over 10.4 m |
| True offset from center, wall fit with no odometry (cm) | −2.8 | −0.4 |
| Detector's reported offset (cm) | +2.2 | +0.3 |
| Detector error vs the wall fit (cm) | 5.0 | 0.7 |
| Cross-track RMS, detector estimate (cm) | 5.7 | 4.2 |

The first-order drift model predicted 5.2 cm of cross-track bias (measured 5.0 cm) and reproduces where the
robot really drove: (k2/k1)·|Δh_e| − Δx_t = 2.4 − 5.2 = −2.8 cm. Positive offsets are left of center.

## 8.3 Centering per logged run (report cards)

Cross-track statistics are the detector's estimates over driving scans.

| Run | Route | Drift correction | Distance (m) | Both walls seen (%) | Mean x_t (cm) | RMS (cm) | p95 (cm) | Max (cm) |
|---|---|---|---|---|---|---|---|---|
| A-off | A | off | 12.1 | 98 | +2.3 | 5.7 | 11.7 | 31.0 |
| A-on | A | on | 10.5 | 100 | +0.2 | 4.2 | 10.9 | 18.1 |
| B1 | B | on | 6.9 | 83 | +2.6 | 7.5 | 14.2 | 28.7 |
| B2 | B | on | 6.2 | 84 | +1.0 | 6.4 | 13.0 | 20.1 |
| B3 | B | on | 6.3 | 80 | +1.6 | 11.4 | 25.6 | 51.9 |
| B4 | side hallway | on | 4.1 | – | +0.4 | 4.7 | 7.2 | – |
| B5 | B | on | 5.5 | 81 | +0.9 | 4.1 | 7.9 | 14.9 |

Mean 6.3 ± 2.6 cm RMS (range 4.1–11.4). Route B has openings in its walls, so about a fifth of each run used a
one-sided estimate, which explains its higher values. The steering never reached its 0.08 rad/s cap on route B.

## 8.4 Row ends (representative session, 2026-11-12)

![A real row-end run](diagrams/real_row_end.png)

| Run | ACQUIRE (s) | Row end at (m) | CREEPING (s) | Stop error (m) | Bias learned (rad/s) |
|---|---|---|---|---|---|
| B1 | 15.1 | 6.9 | 1.5 | +0.1 | 0.00433 |
| B2 | 5.7 | 6.2 | 1.5 | 0.0 | 0.00456 |
| B3 | 5.5 | 6.3 | 1.5 | +0.1 | 0.00445 |
| B5 | 6.7 | 5.5 | 1.5 | 0.0 | 0.00476 |

B1 started beside a wall opening, so ACQUIRE waited 15.1 s for both walls. The end of this hallway is a
T-junction; the cross wall ~2.8 m beyond the stop was never accepted as a row and never tripped the obstacle
stop. Run B4, along the stretch where a side hallway faces a doorway, ended in an early stop where both walls
opened at once (the coincident-gap limitation) and, in the same run, recovered from a 37.9 s LiDAR dropout.

## 8.5 Offline robustness (current code, real hallway scans)

![Robustness sweeps](diagrams/robustness_sweeps.png)

- Scaling the forward axis by 0.25 removed wrong two-row splits from 20 points per row upward; unscaled
  k-means failed in 9–49% of scans at 20–150 points per row.
- Thinned to 10% and 3% of the points (~670 and ~200 per scan), both walls were found in every scan, within
  0.7 and 1.8 cm RMS of the dense result; at 1% (67 points), 95%.
- With added sideways scatter at ~200 points per scan: hallway limits 99% up to 6 cm, 82% at 10 cm, 0% at
  15 cm; field limits 99% at 10 cm and 98% at 15 cm (within 2.7 and 3.5 cm RMS), 24% at 20 cm.

## 8.6 Simulation (synthetic, for planning only)

- Closed loop: a hard start 0.4 m off center at 8° settled in 14–22 s at three gain settings.
- Synthetic cotton field: the hallway configuration could not hold the row at any growth stage; the field
  configuration stopped at 19.5–19.8 m of a 20 m row, kept the 95th-percentile lateral error at 0.9–1.9 cm,
  saw both rows in 95–98% of scans and stayed in FOLLOWING through a 1.5 m gap.
- Surrogate rows of trash cans: at 1.4 m apart the cans fall inside the obstacle box; at 1.6 m, five of six
  runs ended in ROW_END within 0.12 m of the last objects. Rule: about 1.2 m between the facing sides.

## 8.7 Status by component

| Component | Status |
|---|---|
| Detection, center line, steering | Validated indoors; field values drafted and tested offline |
| Row-end detection | Validated indoors (13/13); coincident gaps cause an early, safe stop |
| Obstacle stop | Validated indoors (6/6) |
| Dropout handling | Validated (stop, reset, re-acquire in 1.4 s) |
| Drift correction | Validated on the robot; default on |
| Field configuration | Drafted (`row_line_fit_field.yaml`), offline-tested, not yet run on plants |
| Headland turn, arm interface | Not started |
