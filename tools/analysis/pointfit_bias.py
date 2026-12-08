"""Which estimate of (cross-track, heading) is biased? Three estimators on one recorded run.

Three estimators on the same scans, while the robot drives in FOLLOWING:
  trail-raw   RowLineFit's centroid trail with the EKF pose (what the robot ran)
  trail-corr  the same trail with the gyro drift removed (odom_drift.py)
  point       per-scan wall lines fitted in base_link -- NO odometry at all

Each one fails differently, which is what makes the comparison useful:
  * odometry yaw drift tilts the trail (raw) but cannot touch the point fit;
  * a sensor yaw misalignment tilts the point fit's heading but not the trail's
    (a constant rotation only shifts the trail sideways);
  * the robot crabbing sideways (travel direction != body direction) shows up
    in the point fit's heading but cancels out of the trail's.

usage (ROS Noetic sourced): python3 pointfit_bias.py <bag> [<bag> ...]
First used on the 2026-11-03 fountain run, where it isolated the UM7 gyro bias.
"""
import math
import os
import sys

import numpy as np
import rosbag
import yaml

from _paths import SCRIPTS

sys.path.insert(0, SCRIPTS)
from frame_utils import apply_rigid, chain_to_target, cloud_xyz, rigid_from_transform_msg  # noqa: E402
from odom_drift import YawDriftCorrector  # noqa: E402
from row_line_fit import RowLineFit  # noqa: E402
from row_follower_state import apply_baseline_gate  # noqa: E402

yawq = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))  # noqa: E731


def hallway_cfg():
    cfg = {}
    for name in ("row_line_fit.yaml", "row_line_fit_hallway.yaml"):
        with open(os.path.join(SCRIPTS, "..", "config", name)) as f:
            cfg.update(yaml.safe_load(f) or {})
    return cfg


def point_fit(side_pts, fitter):
    """Line through one wall's points in base_link: (angle, y at x=0)."""
    if len(side_pts) < 30:
        return None
    if len(side_pts) > 600:
        side_pts = side_pts[np.random.default_rng(0).choice(len(side_pts), 600, replace=False)]
    f = fitter._ransac_line(side_pts[:, :2])
    if not f.get("valid"):
        return None
    d = f["direction"] if f["direction"][0] >= 0 else -f["direction"]
    alpha = math.atan2(d[1], d[0])
    p = f["point"]
    return alpha, p[1] - p[0] * math.tan(alpha)


def trail_err(rlf, pose):
    lf, rf = rlf.fit_lines()
    err, _ = apply_baseline_gate(rlf.centerline_error(pose), lf["valid"] and rf["valid"], rlf.baseline_ok())
    return None if err is None else (err["cross_track"], err["heading_error"])


def parked_drift(bag):
    """Offline (non-causal) drift: mean EKF yaw rate over every >= 2 s parked stretch.
    The Oct 28 bags only park at the END, so a causal corrector would learn too late."""
    num = den = 0.0
    start = prev = None
    for _, m, _ in bag.read_messages(topics=["/odometry/filtered"]):
        t, yaw = m.header.stamp.to_sec(), yawq(m.pose.pose.orientation)
        if abs(m.twist.twist.linear.x) < 0.01:
            if start is None:
                start, acc = (t, yaw), 0.0
            else:
                acc += math.atan2(math.sin(yaw - prev[1]), math.cos(yaw - prev[1]))
                if t - start[0] >= 2.0:
                    last = (t - start[0], acc)
        else:
            if start is not None and "last" in locals() and last[0] >= 2.0:
                num, den = num + last[1], den + last[0]
            start = None
            last = (0.0, 0.0)
        prev = (t, yaw)
    if start is not None and "last" in locals() and last[0] >= 2.0:
        num, den = num + last[1], den + last[0]
    return num / den if den else 0.0


def main(path):
    bag = rosbag.Bag(path)
    tfs = {}
    for _, m, _ in bag.read_messages(topics=["/tf_static"]):
        for ts in m.transforms:
            R, t = rigid_from_transform_msg(ts.transform)
            tfs[ts.child_frame_id] = (ts.header.frame_id, R, t)
    R, t = chain_to_target(tfs, "velodyne", "base_link")
    cfg = hallway_cfg()
    rlf_raw, rlf_corr = RowLineFit(overrides=cfg, seed=0), RowLineFit(overrides=cfg, seed=0)
    fitter = RowLineFit(overrides={"ransac_inlier_thresh": 0.05, "ransac_iters": 150}, seed=1)
    drift = YawDriftCorrector()
    drift.rate, drift.learned = parked_drift(bag), True   # preset: apply it from the first scan
    raw = corr = None
    speed = 0.0
    out = {"trail-raw": [], "trail-corr": [], "point": []}
    for topic, m, _ in bag.read_messages(topics=["/velodyne_points", "/odometry/filtered"]):
        if topic == "/odometry/filtered":
            p = m.pose.pose.position
            yaw = yawq(m.pose.pose.orientation)
            raw = (p.x, p.y, yaw)
            corr = drift.update(m.header.stamp.to_sec(), p.x, p.y, yaw, m.twist.twist.linear.x)
            speed = m.twist.twist.linear.x
            continue
        if raw is None:
            continue
        pts = apply_rigid(cloud_xyz(m), R, t)
        rlf_raw.update(pts, pose=raw)
        rlf_corr.update(pts, pose=corr)
        e_raw, e_corr = trail_err(rlf_raw, raw), trail_err(rlf_corr, corr)
        c = rlf_raw.slice_canopy(pts)
        lft = point_fit(c[(c[:, 1] > 0.3) & (c[:, 1] < 2.0)], fitter)
        rgt = point_fit(c[(c[:, 1] < -0.3) & (c[:, 1] > -2.0)], fitter)
        if speed < 0.1 or rlf_raw._scan_i < 60 or not (e_raw and e_corr and lft and rgt):
            continue
        alpha = 0.5 * (lft[0] + rgt[0])
        out["trail-raw"].append(e_raw)
        out["trail-corr"].append(e_corr)
        out["point"].append((-(0.5 * (lft[1] + rgt[1])) * math.cos(alpha), -alpha))
    bag.close()

    print("%d driving scans where all three estimators produced a value; learned drift %+.5f rad/s"
          % (len(out["point"]), drift.rate))
    print("%-11s %11s %11s %11s | %12s %12s" % ("estimator", "xt mean cm", "xt med cm", "xt p95 cm", "he mean deg", "he med deg"))
    for name, vals in out.items():
        a = np.array(vals)
        print("%-11s %+11.2f %+11.2f %11.2f | %+12.2f %+12.2f" % (
            name, 100 * a[:, 0].mean(), 100 * np.median(a[:, 0]), 100 * np.percentile(np.abs(a[:, 0]), 95),
            math.degrees(a[:, 1].mean()), math.degrees(np.median(a[:, 1]))))
    p, c = np.array(out["point"]), np.array(out["trail-corr"])
    print("trail-corr minus point: xt %+.2f cm (rms %.2f), he %+.2f deg (rms %.2f)" % (
        100 * (c[:, 0] - p[:, 0]).mean(), 100 * np.sqrt(np.mean((c[:, 0] - p[:, 0]) ** 2)),
        math.degrees((c[:, 1] - p[:, 1]).mean()), math.degrees(np.sqrt(np.mean((c[:, 1] - p[:, 1]) ** 2)))))


if __name__ == "__main__":
    for p in sys.argv[1:]:
        print("=====", os.path.basename(p))
        main(p)
