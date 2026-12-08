"""Drift-correction A/B on two runs of the same route (the source of the final report's table 5, fig. 9).

On 2026-11-06, fountain.bag drove with drift_correct on and fountain_off.bag with it off: same route,
same boot, same gyro. For each bag, while the robot drives the straight hallway:
  * r      the gyro bias: mean EKF yaw rate over the parked stretches (offline, as pointfit_bias)
  * yaw    raw EKF yaw and the drift-corrected yaw over time, unwrapped, zeroed at the first move
  * x_c    the lever arm: forward distance of each side's per-scan centroid (robot frame)
  * three estimators of (cross-track, heading), same as pointfit_bias.py:
      trail-raw   the centroid trail placed with the raw EKF pose (what a drift_correct:=false run uses)
      trail-corr  the same trail with the drift removed (what a drift_correct:=true run uses)
      point       per-scan wall lines in base_link, no odometry at all (the robot's real pose vs the walls)

usage (ROS Noetic sourced):
    python3 drift_ab.py <run_with_correction_on.bag> <run_with_correction_off.bag> [--out drift_ab.json]
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import rosbag

from _paths import SCRIPTS
from pointfit_bias import hallway_cfg, parked_drift, point_fit, trail_err, yawq

sys.path.insert(0, SCRIPTS)
from frame_utils import apply_rigid, chain_to_target, cloud_xyz, rigid_from_transform_msg  # noqa: E402
from odom_drift import YawDriftCorrector  # noqa: E402
from row_line_fit import RowLineFit  # noqa: E402

MOVING = 0.1   # m/s, same driving test as pointfit_bias.py


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def analyze(path):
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
    r = parked_drift(bag)
    drift = YawDriftCorrector()
    drift.rate, drift.learned = r, True

    odom = []            # (t, raw yaw unwrapped, corrected yaw unwrapped, speed, x, y)
    scans = []           # per driving scan: t, trail-raw, trail-corr, point
    xc = []              # centroid forward distances while driving
    raw = corr = None
    speed = 0.0
    yr = yc = None
    for topic, m, _ in bag.read_messages(topics=["/velodyne_points", "/odometry/filtered"]):
        if topic == "/odometry/filtered":
            p = m.pose.pose.position
            yaw = yawq(m.pose.pose.orientation)
            ts = m.header.stamp.to_sec()
            raw = (p.x, p.y, yaw)
            corr = drift.update(ts, p.x, p.y, yaw, m.twist.twist.linear.x)
            speed = m.twist.twist.linear.x
            yr = yaw if yr is None else yr + wrap(yaw - odom[-1][6])
            yc = corr[2] if yc is None else yc + wrap(corr[2] - odom[-1][7])
            odom.append((ts, yr, yc, speed, p.x, p.y, yaw, corr[2]))
            continue
        if raw is None:
            continue
        pts = apply_rigid(cloud_xyz(m), R, t)
        dbg = rlf_raw.update(pts, pose=raw)
        rlf_corr.update(pts, pose=corr)
        if speed >= MOVING:
            for k in ("left_local", "right_local"):
                if k in dbg:
                    xc.append(float(dbg[k][0]))
        e_raw, e_corr = trail_err(rlf_raw, raw), trail_err(rlf_corr, corr)
        c = rlf_raw.slice_canopy(pts)
        lft = point_fit(c[(c[:, 1] > 0.3) & (c[:, 1] < 2.0)], fitter)
        rgt = point_fit(c[(c[:, 1] < -0.3) & (c[:, 1] > -2.0)], fitter)
        if speed < MOVING or rlf_raw._scan_i < 60 or not (e_raw and e_corr and lft and rgt):
            continue
        alpha = 0.5 * (lft[0] + rgt[0])
        point = (-(0.5 * (lft[1] + rgt[1])) * math.cos(alpha), -alpha)
        scans.append((m.header.stamp.to_sec(), e_raw, e_corr, point))
    bag.close()

    o = np.array([row[:6] for row in odom])
    moving = np.where(o[:, 3] >= MOVING)[0]
    a, b = moving[0], moving[-1]
    t0 = o[a, 0]
    dist = float(np.sum(np.hypot(np.diff(o[a:b + 1, 4]), np.diff(o[a:b + 1, 5]))))
    series_yaw = [(round(o[i, 0] - t0, 2), round(math.degrees(o[i, 1] - o[a, 1]), 2),
                   round(math.degrees(o[i, 2] - o[a, 2]), 2)) for i in range(a, b + 1, 5)]

    est = {}
    for j, name in ((1, "trail-raw"), (2, "trail-corr"), (3, "point")):
        arr = np.array([s[j] for s in scans])
        est[name] = {"xt_mean_cm": round(100 * float(arr[:, 0].mean()), 2),
                     "xt_median_cm": round(100 * float(np.median(arr[:, 0])), 2),
                     "he_mean_deg": round(math.degrees(float(arr[:, 1].mean())), 2),
                     "he_median_deg": round(math.degrees(float(np.median(arr[:, 1]))), 2)}
    series_est = [(round(s[0] - t0, 2),
                   round(100 * s[1][0], 1), round(math.degrees(s[1][1]), 2),
                   round(100 * s[2][0], 1), round(math.degrees(s[2][1]), 2),
                   round(100 * s[3][0], 1), round(math.degrees(s[3][1]), 2)) for s in scans[::3]]
    xc = np.array(xc)
    return {
        "bag": os.path.basename(path),
        "gyro_bias_rad_s": round(r, 5),
        "drive_time_s": round(float(o[b, 0] - t0), 1),
        "drive_dist_m": round(dist, 2),
        "mean_speed_m_s": round(dist / float(o[b, 0] - t0), 3),
        "yaw_change_raw_deg": round(math.degrees(o[b, 1] - o[a, 1]), 2),
        "yaw_change_corr_deg": round(math.degrees(o[b, 2] - o[a, 2]), 2),
        "x_c_mean_m": round(float(xc.mean()), 3),
        "x_c_median_m": round(float(np.median(xc)), 3),
        "x_c_rms_m": round(float(np.sqrt(np.mean(xc ** 2))), 3),
        "n_scans": len(scans),
        "estimators": est,
        "series_yaw": series_yaw,          # (t, raw yaw deg, corrected yaw deg)
        "series_est": series_est,          # (t, raw xt cm, raw he deg, corr xt, corr he, point xt, point he)
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Drift-correction A/B on two runs of the same route.")
    ap.add_argument("bag_on", help="run recorded with drift_correct:=true")
    ap.add_argument("bag_off", help="run recorded with drift_correct:=false")
    ap.add_argument("--out", default="drift_ab.json", help="JSON file to write (series for plotting)")
    args = ap.parse_args()
    runs = {"on": analyze(args.bag_on), "off": analyze(args.bag_off)}
    out = args.out
    with open(out, "w") as f:
        json.dump(runs, f)
    for k, v in runs.items():
        print("== Correction %s (%s): r=%+.5f rad/s, drove %.1f m in %.1f s (%.3f m/s)"
              % (k, v["bag"], v["gyro_bias_rad_s"], v["drive_dist_m"], v["drive_time_s"], v["mean_speed_m_s"]))
        print("   yaw change while driving: raw %+.2f deg, corrected %+.2f deg | x_c mean %.3f median %.3f rms %.3f m"
              % (v["yaw_change_raw_deg"], v["yaw_change_corr_deg"], v["x_c_mean_m"], v["x_c_median_m"], v["x_c_rms_m"]))
        for name, e in v["estimators"].items():
            print("   %-10s xt mean %+6.2f cm (median %+6.2f) | he mean %+5.2f deg (median %+5.2f)"
                  % (name, e["xt_mean_cm"], e["xt_median_cm"], e["he_mean_deg"], e["he_median_deg"]))
        print("   %d driving scans" % v["n_scans"])
    print("wrote", out)
