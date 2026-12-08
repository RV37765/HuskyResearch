# 3. From laser pulse to motion

This page follows one scan from the moment the lasers fire to the moment the wheels get a command. The
loop repeats every 101 ms (9.9 Hz), and on the robot all of it takes 33–43 ms.

## Part A: how the VLP-16 measures

![How the VLP-16 sees](diagrams/lidar_basics.png)

- **Time of flight.** Each laser fires a short pulse of 903 nm (infrared) light. The sensor times the
  round trip of the reflection; light covers one metre of distance and back in about 6.7 ns. The result is a
  range (up to about 100 m) and a reflection intensity for that pulse.
- **16 beams, one column.** The 16 lasers are stacked in a fan from −15° to +15°, 2° apart, and fire in
  sequence. Mounted 0.51 m above the ground, the lowest beam reaches the ground about 1.9 m ahead, the next
  ones at 2.2, 2.6, 3.2 and 4.2 m. Those rings of ground points are visible in every raw scan.
- **Spinning.** The head turns about 10 times per second and fires every 0.2° of rotation: 1,800 columns ×
  16 beams ≈ 28,800 points per turn, about 300,000 per second.
- **What a row returns.** Beams hit a row only where the fan intersects it, so a plant or wall gets a handful
  of rings at different heights. Closer objects get fewer, more widely spaced rings; this is why the canopy
  slice and the shape checks are tuned the way they are.
- **Getting the data out.** The sensor streams UDP packets over Ethernet (its own port on the robot,
  `enp1s0`, bridged into `br0`). The velodyne driver assembles each turn and the pointcloud nodelet converts it
  to a `sensor_msgs/PointCloud2` on `/velodyne_points`, in the sensor's own frame.
- **Upside down.** The VLP-16 is mounted inverted. The fan is symmetric, so coverage is unchanged, but the
  data is mirrored: the sensor's left is the robot's right. The robot description rolls the `velodyne` frame
  by 180°, and the node transforms every point into `base_link` before using it.

The raw result looks like this (top view, one real hallway scan); panel (b) shows what survives the slice:

![One real scan](diagrams/real_scan.png)

## Part B: one scan, step by step

![From laser pulse to wheel command](diagrams/scan_to_command.png)

| # | Step | Code | What happens |
|---|---|---|---|
| 1 | Receive | `row_follower_v3._on_cloud`, `frame_utils.cloud_xyz` | The cloud arrives (~28,800 points). If more than 1 s passed since the last one, the detector is reset first. |
| 2 | Transform | `frame_utils.apply_rigid` | Points move from the sensor frame into `base_link` with the static transform from `/tf_static` (built once; no transform, no driving). |
| 3 | Slice | `RowLineFit.slice_canopy` | Keep 0.20–1.20 m above `base_link`, 0.3–5.0 m ahead, \|y\| ≤ 2.0 m (hallway). Field mode measures heights from a ground plane fitted with RANSAC every scan, keeps 0.08–1.30 m and \|y\| ≤ 0.9 m. About 6,700 points survive in the hallway. |
| 4 | Sample | `RowLineFit.update` | At most 1,500 of them, drawn with a fixed seed so replays are repeatable. |
| 5 | Split | `RowLineFit.cluster_two_rows` | k-means with k = 2 on (s·x, y) with s = 0.25: rows are long in x and close in y, so the forward axis counts for a quarter. Four starts, up to 25 iterations each, the best valid split kept. |
| 6 | Check | same | Separation ≥ 0.30 m; thickness (1.4826 × MAD of distances to the cluster's own line) ≤ 0.12 m; coverage ≥ 60% of the slice's forward extent. Both pass: two rows. One passes: that row only. None: the whole slice is tested as one row. |
| 7 | Centroid | same | One point per accepted row: the mean of its points, typically 1.4–1.5 m ahead. |
| 8 | Remember | `RowLineFit.update`, `odom_drift` | The centroid is placed in the `odom` frame with the drift-corrected pose and kept for 15 scans (1.5 s); older entries expire even without new ones. |
| 9 | Fit | `RowLineFit.fit_lines` | RANSAC line per side. With ≤ 20 centroids every pair is tried (deterministic). Valid if ≥ 4 centroids and ≥ 60% lie within 0.08 m; direction refitted by SVD on the inliers. |
| 10 | Center line | `RowLineFit.centerline_error` | Both lines valid: midway, averaged direction. One line valid: that line shifted inward by the half-spacing w (1.15 m hallway, 0.457 m field). Gives x_t and h_e. |
| 11 | Gate | `apply_baseline_gate` | The direction is used only after 0.05 m of travel within the window (a parked robot's centroids sit on one point). |
| 12 | Steer | `steering_command` | ω = clip(−(0.3·x_t + 0.3·h_e), ±0.08 rad/s). With no valid line, the previous command is halved each scan. |
| 13 | Decide | `step_state`, `safety` | The state picks the speed (0.20 / 0.05 / 0 m/s). An obstacle hold or a pause zeroes the command. |
| 14 | Move | `/cmd_vel` → twist_mux | Priority 1, below the joystick (10). If the node goes silent for 0.5 s, twist_mux stops the robot. |

A moment of a real run in the robot frame, after step 10:

![Line fits on a real scan](diagrams/real_line_fit.png)

## The geometry behind steps 10–12

![Row geometry](diagrams/row_geometry.png)

(a) The anchor **a** lies midway between the fitted points; **n** is the left-pointing normal of the center
line's direction ψ. With the robot at **p** and heading θ:

- cross-track error: x_t = (**p** − **a**) · **n**
- heading error: h_e = wrap(θ − ψ)
- steering: ω = clip(−(k1·x_t + k2·h_e), ±ω_max), with k1 = 0.3 rad/(s·m), k2 = 0.3 1/s, ω_max = 0.08 rad/s

For small errors x_t changes at v·h_e and h_e at ω, which gives a second-order loop
d²x_t/dt² + k2·dx_t/dt + v·k1·x_t = 0, with natural frequency ω_n = √(v·k1) = 0.245 rad/s and damping
ζ = k2 / (2√(v·k1)) = 0.61 at v = 0.20 m/s. An offset decays with a time constant of 6.7 s (1.3 m of travel),
settles in about 27 s (5.3 m) and overshoots by about 9%. The same model gives the gain rule for the field:
k1 = ω_n²/v, k2 = 2ζω_n (raising k1 to 1.2 and k2 to 0.6 halves the time constant at the same damping).

(b) Why gyro drift matters: centroids are placed with the odometry pose, so a yaw drifting at rate r rotates
the older centroids. In the robot frame the fitted line tilts about the newest centroid, x_c ≈ 1.45 m ahead:

- heading bias Δh_e ≈ −r·x_c / v
- cross-track bias Δx_t ≈ x_c·|Δh_e| = r·x_c² / v

At r = 0.005 rad/s and v = 0.2 m/s that is about −2.1° and +5.3 cm, and it grows as 1/v, so it is four times
worse at creeping speed. The drift correction (see [Decision logic](04_decision_logic.md)) removes it.

## Timing budget

| Item | Time |
|---|---|
| Time between scans | 101 ms (9.9 Hz) |
| Processing per scan on the robot | 33–43 ms |
| twist_mux timeout if the node goes silent | 0.5 s |
| Detector reset after a gap in scans | 1 s |
| Row-end countdown (CREEPING with no line) | 15 scans = 1.5 s |
| Startup hold to learn the gyro bias | up to 4 s |

`tools/analysis/profile_proc.py` measures the per-stage timing on any recorded run.
