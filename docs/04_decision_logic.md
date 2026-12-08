# 4. Decision logic

Every decision the robot makes comes from a small set of rules. This page lists them with their
thresholds, the reason each exists, and where it lives in the code.

![Decision logic](diagrams/decision_logic.png)

## 4.1 Is this a row? (every scan, `row_line_fit.py`)

k-means always returns two clusters, even with one row or none in view, so each candidate split must
pass geometric checks before it counts.

| Check | Rule (hallway / field) | Why |
|---|---|---|
| Separation | Cluster centers ≥ 0.30 m apart sideways | Rejects one row cut lengthwise into two |
| Thickness | 1.4826 × median absolute deviation of the points' distances to the cluster's **own** best-fit line ≤ 0.12 m / 0.20 m | A row is a thin line; a blend of two rows is thick. Measured about the cluster's own line, so a row seen at an angle still passes; the median ignores a few stray points |
| Coverage | Each cluster spans ≥ 60% of the slice's forward extent | A wrong split along the travel direction leaves each cluster with only about half |
| Enough points | ≥ 12 canopy points to try at all | Too few points cannot define two rows |

Outcomes:

- **Both clusters pass:** two rows this scan.
- **One passes:** that row only. Clutter against one row (a trash can by a wall, a weedy patch) cannot throw
  away a clean row on the other side.
- **Neither passes:** the whole slice is tested as a single row with the same checks; otherwise no row this
  scan.

Why a geometric line model instead of a single "row-likeness" score: a scalar linearity score (from the
eigenvalues of the point covariance) over an elongated forward window rated uniformly random points at
0.965, above its 0.80 acceptance threshold, so it could not tell rows from clutter. Explicit checks on an
explicit line can.

## 4.2 Is the line trustworthy? (over 1.5 s, `row_line_fit.py`, `row_follower_state.py`)

| Rule | Value | Why |
|---|---|---|
| Window | Centroids from the last 15 scans (1.5 s) per side; older ones expire | Enough points for a direction, recent enough to follow the row |
| Minimum points | ≥ 4 centroids | A line needs support |
| Agreement | ≥ 60% of centroids within 0.08 m (hallway) / 0.12 m (field) of the RANSAC line | Rejects scattered, inconsistent centroids |
| Deterministic RANSAC | All point pairs tried when ≤ 20 centroids | Same input, same line: no scan-to-scan jitter, exact replays |
| Travel baseline | Direction used only after ≥ 0.05 m of travel in the window | A parked robot's centroids collapse to one point and give no direction |

`any_valid()` (at least one valid line) and `both_valid()` drive the state machine.

## 4.3 The state machine (`row_follower_state.step_state`)

![State machine](diagrams/state_machine.png)

| From | Condition | To | Speed |
|---|---|---|---|
| (start) | node starts; holds still up to 4 s to learn the gyro bias | ACQUIRE | 0.05 m/s |
| ACQUIRE | both rows have a valid line | FOLLOWING | 0.20 m/s |
| FOLLOWING | at least one valid line | FOLLOWING (gap on one side is bridged) | 0.20 m/s |
| FOLLOWING | no valid line on either side | CREEPING | 0.05 m/s |
| CREEPING | one line returns | CREEPING, countdown restarts | 0.05 m/s |
| CREEPING | both lines return | FOLLOWING | 0.20 m/s |
| CREEPING | 15 consecutive scans (1.5 s) with no line | ROW_END | 0 |
| ROW_END | (terminal in this version) | ROW_END | 0 |

ACQUIRE waits for **both** rows, so start each run with solid rows (or walls) on both sides. ROW_END stays
stopped; restart the node to drive again. The turn into the next row is not built yet.

**Known limitation:** the rule treats a simultaneous loss of both lines as a row end. Where both rows have a
gap at the same place (a side hallway facing a doorway indoors; plants missing from both rows outdoors), the
robot stops after 1.5 s of creeping (about 8 cm) instead of crossing the gap. It is a safe stop, and the fix
is planned: see [Known issues](09_known_issues_and_next_steps.md).

## 4.4 Steering (`row_follower_state.steering_command`)

- ω = clip(−(k_lateral · x_t + k_heading · h_e), ±max_angular), defaults 0.3, 0.3, 0.08 rad/s.
- Both errors are "robot relative to the row" (positive = left), so both terms are negative feedback.
- With no valid line, the previous command is halved every scan: the robot straightens out instead of
  holding a turn while blind.
- A one-sided estimate (one valid line shifted by w) is used for steering in FOLLOWING, but ACQUIRE needs
  both lines before trusting FOLLOWING.

## 4.5 Safety: who controls the wheels

| Layer | Rule | Where |
|---|---|---|
| Operator | Holding L1 + left stick publishes `/joy_teleop/cmd_vel`, which twist_mux ranks at priority 10, above the node's `/cmd_vel` (priority 1). Releasing L1 hands control back. | twist_mux (robot bringup) |
| Pause | `rostopic pub -1 /row_follower_v3/pause std_msgs/Bool "data: true"` holds the robot hands-free; `"data: false"` resumes | `row_follower_v3.py` |
| Obstacle stop | Points counted in a box 0.3–1.5 m ahead, \|y\| ≤ 0.435 m (slightly wider than the robot), 0.05–1.2 m above `base_link`. ≥ 20 points in 3 consecutive scans → hold (speed and turn zeroed). 10 consecutive clear scans (~1 s) → release. | `safety.py` |
| Sensor dropout | No scans → the node publishes nothing → twist_mux stops the robot after 0.5 s. When scans return after a gap > 1 s, the detector is reset and the robot re-acquires the rows. | twist_mux, `row_follower_v3.py` |
| Missing transform | Without the sensor → base_link transform the node never drives | `row_follower_v3.py` |

The obstacle thresholds come from data: in 2,968 recorded scans of hallway driving, the box never held more
than 3 points, while a person-sized object at 1 m returns hundreds. Offline, an object injected into
recorded scans was held within 0.2 s and released 0.9 s after it left (`tools/analysis/inject_person.py`).

Practical notes:

- A person walking within about 2 m beside the robot looks like a wall and can disturb the row fit. Walk
  behind the robot during runs.
- An accidental touch of L1 makes the joystick override the node for that moment (seen in a log as zero
  commands from `/joy_teleop/cmd_vel`).

## 4.6 Gyro drift correction (`odom_drift.YawDriftCorrector`)

The UM7 reports about +0.005 rad/s of yaw rate while the robot is parked (0.0032–0.0051 rad/s across power-ups),
about 17° per minute of false turning, which the EKF integrates into the heading. Because centroids are
placed with that heading, the fitted rows tilt and the robot settles off center
([geometry](03_from_laser_to_motion.md#the-geometry-behind-steps-1012)). The correction is the standard one for a
constant gyro bias: measure it while not rotating, then subtract it.

| Rule | Value |
|---|---|
| Learn when | Forward speed < 0.01 m/s for ≥ 2 s |
| Accept the estimate when | \|rate\| ≤ 0.02 rad/s and no sample-to-sample turn faster than 0.1 rad/s (someone turning the robot by hand or joystick) |
| Bias estimate | r̂ = (θ_u(t) − θ_u(t_p)) / (t − t_p) over the parked interval (unwrapped yaw) |
| Correction | c_k = c_(k−1) + r̂·Δt; heading θ̃ = θ − c; position rebuilt from the odometry increments rotated by −c |
| Startup | Holds still for up to 4 s to learn the bias, and re-learns at every stop |
| Default | On (`drift_correct:=true`) since November 2026 |

Effect, measured with an odometry-free wall fit on the same route the same day: the robot's true offset went
from 2.8 cm to 0.4 cm, and the odometry heading drift over the run from +16.2° to −0.2°.
