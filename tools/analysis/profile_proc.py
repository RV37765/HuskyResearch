"""Time each stage of the per-scan detector on recorded scans.

Reports the mean time per scan for reading the cloud, transforming it into base_link, RowLineFit.update()
and the fit/validity/error queries, over the first `--scans` scans of a bag (the first 10 are skipped as
warm-up). The scans arrive every ~101 ms, so the total must stay well below that; the robot's onboard
computer measured 33-43 ms per scan in November 2026.

usage (ROS Noetic sourced): python3 profile_proc.py [<bag>] [--scans 120]
"""
import argparse
import os
import sys
import time

import numpy as np
import rosbag

from _paths import BAGS, SCRIPTS

sys.path.insert(0, SCRIPTS)
from frame_utils import apply_rigid, chain_to_target, cloud_xyz, rigid_from_transform_msg  # noqa: E402
from row_line_fit import RowLineFit  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description="Per-stage timing of the detector on recorded scans.")
    ap.add_argument("bag", nargs="?", default=os.path.join(BAGS, "run2.bag"))
    ap.add_argument("--scans", type=int, default=120)
    args = ap.parse_args()

    bag = rosbag.Bag(args.bag)
    tfs = {}
    for _, m, _ in bag.read_messages(topics=["/tf_static"]):
        for ts in m.transforms:
            R, t = rigid_from_transform_msg(ts.transform)
            tfs[ts.child_frame_id] = (ts.header.frame_id, R, t)
    R, t = chain_to_target(tfs, "velodyne", "base_link")
    rlf = RowLineFit(overrides={"roi_y_abs_max": 2.0, "row_half_width": 1.15}, seed=0)
    stages = {"read cloud": [], "transform to base_link": [], "RowLineFit.update": [], "fit/valid/error queries": []}
    raw = None
    for n, (_, m, _) in enumerate(bag.read_messages(topics=["/velodyne_points"]), 1):
        if n > args.scans:
            break
        t0 = time.perf_counter()
        raw = cloud_xyz(m)
        t1 = time.perf_counter()
        pts = apply_rigid(raw, R, t)
        t2 = time.perf_counter()
        rlf.update(pts, pose=(0.0, 0.0, 0.0))
        t3 = time.perf_counter()
        rlf.any_valid()
        rlf.both_valid()
        rlf.centerline_error((0.0, 0.0, 0.0))
        t4 = time.perf_counter()
        for k, v in zip(stages, (t1 - t0, t2 - t1, t3 - t2, t4 - t3)):
            stages[k].append(v * 1000)
    bag.close()
    print("raw cloud points per scan: %d" % (len(raw) if raw is not None else 0))
    total = 0.0
    for k, v in stages.items():
        mean = float(np.mean(v[10:])) if len(v) > 10 else float("nan")
        total += mean
        print("  %-26s mean %6.1f ms" % (k, mean))
    print("  %-26s      %6.1f ms per scan (scan period ~101 ms; robot: 33-43 ms)" % ("total", total))


if __name__ == "__main__":
    main()
