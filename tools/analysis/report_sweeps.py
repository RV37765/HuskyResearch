"""Offline robustness sweeps on the current detector code (the source of the final report's fig. 8).

Runs on Windows, macOS or Linux without ROS: bags are read with the pure-Python `rosbags` package
(pip install rosbags numpy pyyaml).
  A) point thinning   -- real hallway scans (default: run1.bag of 2026-10-28, scans 200-400, a clean
                         straight stretch), a random fraction of canopy points kept, hallway config.
  B) lateral scatter  -- the same scans thinned to 3% (~200 points/scan), Gaussian noise added to each
                         point's sideways coordinate (plant-like scatter), hallway limits vs field limits.
  C) k-means split    -- clean synthetic rows (no bag): wrong-split rate against points per row, for
                         unscaled k-means (cluster_x_scale 1.0) and the current 0.25.

    python report_sweeps.py <bag> [--first 200] [--last 400] [--out report_sweeps.json]
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

from _paths import BAGS, SCRIPTS

sys.path.insert(0, SCRIPTS)
from frame_utils import apply_rigid, chain_to_target, cloud_xyz, rigid_from_transform_msg  # noqa: E402
from row_line_fit import RowLineFit  # noqa: E402

CFG = Path(SCRIPTS).parent / "config"
TS = get_typestore(Stores.ROS1_NOETIC)


def load_cfg(env):
    cfg = {}
    cfg.update(yaml.safe_load(open(CFG / "row_line_fit.yaml")) or {})
    cfg.update(yaml.safe_load(open(CFG / ("row_line_fit_%s.yaml" % env))) or {})
    return cfg


HALL = load_cfg("hallway")
FIELD_GATES = {k: load_cfg("field")[k] for k in ("max_cluster_y_spread", "ransac_inlier_thresh")}


def yaw_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cache_scans(bag_path, a=200, b=400):
    probe = RowLineFit(overrides=HALL, seed=0)
    scans, pose, i = [], (0.0, 0.0, 0.0), 0
    with Reader(Path(bag_path)) as r:
        for c in r.connections:
            try:
                TS.register(get_types_from_msg(c.msgdef.data, c.msgtype))
            except Exception:
                pass
        static = {}
        for c, _, raw in r.messages(connections=[c for c in r.connections if c.topic == "/tf_static"]):
            for ts in TS.deserialize_ros1(raw, c.msgtype).transforms:
                R, t = rigid_from_transform_msg(ts.transform)
                static[ts.child_frame_id] = (ts.header.frame_id, R, t)
        rt = None
        want = [c for c in r.connections if c.topic in ("/velodyne_points", "/odometry/filtered")]
        for c, _, raw in r.messages(connections=want):
            msg = TS.deserialize_ros1(raw, c.msgtype)
            if c.topic == "/odometry/filtered":
                p = msg.pose.pose.position
                pose = (p.x, p.y, yaw_q(msg.pose.pose.orientation))
                continue
            i += 1
            if i < a:
                continue
            if i >= b:
                break
            if rt is None:
                rt = chain_to_target(static, msg.header.frame_id, "base_link")
            scans.append((probe.slice_canopy(apply_rigid(cloud_xyz(msg), *rt)), pose))
    return scans


def run(scans, thin, cfg, seed=1):
    rng = np.random.default_rng(seed)
    rlf = RowLineFit(overrides=cfg, seed=0)
    out = []
    for canopy, pose in scans:
        d = rlf.update(thin(canopy, rng), pose=pose)
        err = rlf.centerline_error(pose)
        out.append((d["status"], d["n_canopy"], None if err is None else err["cross_track"]))
    return out


def summarize(res, ref_xt=None, warm=20):
    st = [o[0] for o in res][warm:]
    xt = np.array([np.nan if o[2] is None else o[2] for o in res])
    s = {
        "pts_per_scan": float(np.mean([o[1] for o in res])),
        "both_pct": 100.0 * float(np.mean([v == "both" for v in st])),
        "one_side_pct": 100.0 * float(np.mean([v == "one_side" for v in st])),
        "none_pct": 100.0 * float(np.mean([v == "none" for v in st])),
    }
    if ref_xt is not None:
        dlt = (xt - ref_xt)[warm:]
        dlt = dlt[~np.isnan(dlt)]
        s["xt_err_rms_cm"] = float(np.sqrt(np.mean(dlt ** 2)) * 100) if len(dlt) else None
    return s


def keep(frac):
    return lambda c, r: c[r.random(len(c)) < frac]


def jitter(frac, sigma):
    def f(c, r):
        c = c[r.random(len(c)) < frac].copy()
        c[:, 1] += r.normal(0.0, sigma, len(c))
        return c
    return f


def synth_scan(rng, n, hw=0.45, jit=0.02):
    out = []
    for side in (hw, -hw):
        x = rng.uniform(0.3, 4.0, n)
        y = side + rng.normal(0, jit, n)
        out.append(np.column_stack((x, y, np.full(n, 0.35))))
    return np.vstack(out)


def main():
    ap = argparse.ArgumentParser(description="Offline robustness sweeps on the current detector code.")
    ap.add_argument("bag", nargs="?", default=str(Path(BAGS) / "run1.bag"),
                    help="a straight-hallway run (default: $HUSKY_BAGS/run1.bag)")
    ap.add_argument("--first", type=int, default=200, help="first scan used (default 200)")
    ap.add_argument("--last", type=int, default=400, help="scan to stop at (default 400)")
    ap.add_argument("--out", default="report_sweeps.json", help="JSON file to write")
    args = ap.parse_args()
    out_path = Path(args.out)
    result = {"config_hallway_gates": {k: HALL[k] for k in ("max_cluster_y_spread", "ransac_inlier_thresh")},
              "config_field_gates": FIELD_GATES}

    scans = cache_scans(Path(args.bag), args.first, args.last)
    result["n_scans"] = len(scans)
    result["dense_pts_per_scan"] = float(np.mean([len(s[0]) for s in scans]))
    print("cached %d scans, %.0f canopy points/scan" % (len(scans), result["dense_pts_per_scan"]), flush=True)
    dense = run(scans, lambda c, r: c, HALL)
    ref_xt = np.array([np.nan if o[2] is None else o[2] for o in dense])

    result["thinning"] = []
    for frac in (1.0, 0.1, 0.03, 0.01, 0.005, 0.002):
        s = summarize(run(scans, keep(frac), HALL), ref_xt)
        s["keep_pct"] = frac * 100
        result["thinning"].append(s)
        print("keep %5.1f%% %s" % (frac * 100, s), flush=True)

    result["scatter"] = []
    for sigma in (0.0, 0.03, 0.06, 0.10, 0.15, 0.20, 0.25):
        for name, cfg in (("hallway", HALL), ("field", dict(HALL, **FIELD_GATES))):
            s = summarize(run(scans, jitter(0.03, sigma), cfg), ref_xt)
            s.update({"sigma_cm": sigma * 100, "gates": name})
            result["scatter"].append(s)
            print("sigma %2.0f cm %-8s %s" % (sigma * 100, name, s), flush=True)

    result["kmeans_split"] = []
    for n in (6, 10, 20, 50, 150, 1000):
        for xsc in (1.0, 0.25):
            rng = np.random.default_rng(11)
            rlf = RowLineFit(overrides={"cluster_x_scale": xsc, "max_cluster_points": 100000}, seed=0)
            bad = sum(rlf.update(synth_scan(rng, n), pose=(0, 0, 0))["status"] != "both" for _ in range(400))
            result["kmeans_split"].append({"pts_per_side": n, "x_scale": xsc, "fail_pct": 100.0 * bad / 400})
            print("k-means n=%4d x_scale=%.2f fail %.1f%%" % (n, xsc, 100.0 * bad / 400), flush=True)

    out_path.write_text(json.dumps(result, indent=1))
    print("wrote", out_path)


if __name__ == "__main__":
    main()
