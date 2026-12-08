# 7. Configuration reference

## 7.1 How settings are loaded

`row_follower_v3.launch` loads three layers into the node's `~row_line_fit` namespace, later layers winning:

1. `src/husky_custom_sim/config/row_line_fit.yaml`: shared base values
2. `src/husky_custom_sim/config/row_line_fit_<env>.yaml`: environment overlay (`env:=hallway` default, or `env:=field`)
3. launch arguments: `row_half_width`, `roi_y_abs_max`, `z_min`, `z_max`

Keys missing from all three fall back to the defaults in `row_line_fit.py` (`DEFAULTS`). Node-level settings
(gains, safety, drift) are separate parameters set by the launch file. To try any detector key offline, use
`replay_bag_log.py --override KEY=VALUE`.

To add a site or a crop stage, copy an overlay to a new file, for example `row_line_fit_cotton_young.yaml`, and
launch with `env:=cotton_young`. Keep environment values out of the base file.

## 7.2 Detector (`row_line_fit`)

| Key | Base | Hallway | Field | Meaning |
|---|---|---|---|---|
| `ground_mode` | `base_link`* | | `plane` | Heights above `base_link`, or above a RANSAC ground plane fitted each scan |
| `z_min`, `z_max` | 0.05, 0.70 | 0.20, 1.20 | 0.08, 1.30 | Height band kept (m) |
| `roi_x_min`, `roi_x_max` | 0.3, 5.0 | | | Forward range kept (m) |
| `roi_y_abs_max` | 1.2 | 2.0 | 0.90 | Side view each way (m); should include both rows and exclude the next ones |
| `max_cluster_points` | 1500* | | | Points clustered per scan (seeded sample) |
| `min_points_for_cluster` | 12 | | | Canopy points needed to try clustering |
| `cluster_mode` | `kmeans` | | | `kmeans` (validated) or `dbscan` (offline-tested alternative) |
| `cluster_x_scale` | 0.25* | | | Forward-axis weight in k-means distances |
| `kmeans_iters`, `kmeans_restarts` | 25, 4 | | | k-means iterations and starts |
| `min_cluster_separation_y` | 0.30 | | 0.30 | Minimum sideways distance between the two cluster centers (m) |
| `max_cluster_y_spread` | 0.12 | | 0.20 | Maximum thickness (1.4826 × MAD about the cluster's own line, m) |
| `min_cluster_x_coverage` | 0.6 | | | Fraction of the slice's forward extent each cluster must span |
| `window_size` | 15 | | | Scans of centroids kept per side (1.5 s) |
| `ransac_iters` | 100 | | | Random RANSAC trials when more than 20 centroids (all pairs otherwise) |
| `ransac_inlier_thresh` | 0.08 | | 0.12 | Inlier distance to a candidate line (m) |
| `ransac_min_inlier_frac`, `min_fit_points` | 0.6, 4 | | | A line is valid with ≥ 60% inliers and ≥ 4 centroids |
| `min_baseline_m` | 0.05* | | | Travel needed in the window before the direction is used (m) |
| `row_half_width` | 0.45 | 1.15 | 0.457 | Half the row spacing: shift for a one-sided center line (m) |
| `ground_inlier_thresh`, `ground_min_inliers`, `ground_iters`, `ground_max_tilt_deg` | 0.04*, 60*, 60*, 20* | | | Ground-plane fit (field mode) |
| `dbscan_eps`, `dbscan_min_samples` | 0.25, 4 | | | Only for `cluster_mode: dbscan` |

\* code default in `row_line_fit.py`, not listed in the base YAML.

Where the field values come from: Georgia cotton is commonly planted in 36-in (0.914 m) rows, so the
half-spacing is 0.457 m and a ±0.9 m view takes in both plant lines while excluding the next rows at
±1.37 m. The band 0.08–1.30 m above the fitted ground keeps young plants (~0.35 m) and the tops of mature
ones. The thickness and inlier limits are sized for 10–15 cm of lateral plant scatter: on real scans with
added scatter they kept both rows in 98% of scans at 15 cm (24% at 20 cm), where the hallway limits failed
from 15 cm (`tools/analysis/report_sweeps.py`). The field values have not yet been tested on real plants.

![Field configuration](diagrams/field_config.png)

## 7.3 Node (`row_follower_v3`)

| Parameter | Default | Meaning |
|---|---|---|
| `~k_lateral`, `~k_heading` | 0.3, 0.3 | Steering gains on cross-track (rad/s per m) and heading (1/s) |
| `~max_angular` | 0.08 | Turn-rate cap (rad/s) |
| `~target_frame` | `base_link` | Frame the points are transformed into |
| `~cloud_topic`, `~odom_topic` | `/velodyne_points`, `/odometry/filtered` | Inputs |
| `~obstacle_stop` | true | Forward obstacle stop |
| `~obstacle/x_min`, `x_max`, `half_width` | 0.3, 1.5, 0.435 | Obstacle box ahead of `base_link` (m) |
| `~obstacle/z_min`, `z_max` | 0.05, 1.2 | Box height band (m) |
| `~obstacle/min_points`, `trigger_scans`, `clear_scans` | 20, 3, 10 | Hold after 3 scans with ≥ 20 points; release after 10 clear scans |
| `~drift_correct` | true | Gyro drift correction |
| `~startup_hold_sec` | 4.0 | Hold at start to learn the gyro bias (s) |
| `~stall_reset_sec` | 1.0 | Reset the detector after a gap in scans this long (s) |

Code constants: forward speed 0.20 m/s and creep speed 0.05 m/s (`row_follower_v3.py`); drift learning when
slower than 0.01 m/s for 2 s, rate accepted up to 0.02 rad/s, a stretch discarded on a turn faster than
0.1 rad/s (`odom_drift.py`).

## 7.4 Tuning guidance

- **New site:** park between the rows and run `measure_corridor.py`. Set `row_half_width` to half the
  measured spacing and `roi_y_abs_max` so the view covers both rows but not the next ones.
- **Gains:** for small errors the loop is d²x_t/dt² + k2·dx_t/dt + v·k1·x_t = 0, so ω_n = √(v·k1) and
  ζ = k2 / (2ω_n). The defaults give ζ = 0.61 and a 6.7 s time constant at 0.2 m/s. To halve the time constant
  at the same damping use k1 = 1.2, k2 = 0.6 and raise `max_angular` so it is rarely reached. Predict first with
  `tools/analysis/gain_sweep_sim.py`, then check the report card's STEERING (saturation) and TRACKING sections.
- **Clearance in the field:** between 36-in rows the 70.1 cm robot has about 10.6 cm per side to the plant
  lines, so field tuning must hold |x_t| within about 10 cm.
- **Obstacle box in narrow rows:** the box edge (±0.435 m) is only about 2 cm inside the 36-in plant lines
  (±0.457 m). Leaves reaching into the furrow will trip it, as will surrogate objects placed too close (trash
  cans 1.4 m apart did in simulation; about 1.2 m between the facing sides of opposite objects works). Adjust
  `half_width` / `min_points` for the crop stage, and disable the stop only with an operator at the controller.
- **Plant scatter:** if real plants scatter more than 15 cm across the row, widen `max_cluster_y_spread` and
  `ransac_inlier_thresh` together and re-check with `report_sweeps.py` and the field bags.
