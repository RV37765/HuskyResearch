"""Check the field configuration's ground-plane fit on real scans.

Runs RowLineFit's per-scan RANSAC ground plane (ground_mode: plane, used by the field overlay) on every
tenth scan of a bag and reports how often the fit succeeded, the floor height relative to base_link and
the apparent tilt. On the 2026-10-28 hallway runs the plane was found 0.125 m below base_link in every
sampled scan. Run it on the first outdoor bags to confirm the plane before trusting field heights.

usage (ROS Noetic sourced): python3 ground_real.py [<bag>] [--every 10]
"""
import argparse
import math
import os
import sys

import numpy as np
import rosbag

from _paths import BAGS, SCRIPTS

sys.path.insert(0, SCRIPTS)
from frame_utils import apply_rigid, chain_to_target, cloud_xyz, rigid_from_transform_msg  # noqa: E402
from row_line_fit import RowLineFit  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description="Ground-plane fit on real scans.")
    ap.add_argument("bag", nargs="?", default=os.path.join(BAGS, "run2.bag"))
    ap.add_argument("--every", type=int, default=10, help="use every n-th scan")
    args = ap.parse_args()

    bag = rosbag.Bag(args.bag)
    tfs = {}
    for _, m, _ in bag.read_messages(topics=["/tf_static"]):
        for ts in m.transforms:
            R, t = rigid_from_transform_msg(ts.transform)
            tfs[ts.child_frame_id] = (ts.header.frame_id, R, t)
    R, t = chain_to_target(tfs, "velodyne", "base_link")
    rlf = RowLineFit(overrides={"ground_mode": "plane", "z_min": 0.33, "z_max": 1.33, "roi_y_abs_max": 2.0}, seed=0)
    ok = n = 0
    heights, pitch, roll = [], [], []
    for i, (_, m, _) in enumerate(bag.read_messages(topics=["/velodyne_points"])):
        if i % args.every:
            continue
        n += 1
        rlf.slice_canopy(apply_rigid(cloud_xyz(m), R, t))
        if rlf.ground_ok:
            ok += 1
            a, b, c = rlf.last_ground
            heights.append(c)
            pitch.append(math.degrees(math.atan(a)))
            roll.append(math.degrees(math.atan(b)))
    bag.close()
    print("ground fit succeeded on %d/%d sampled scans" % (ok, n))
    if not heights:
        return
    h = np.array(heights)
    print("floor height relative to base_link: median %.3f m (base_link %.3f m above the floor), p5-p95 %.3f..%.3f m"
          % (np.median(h), -np.median(h), np.percentile(h, 5), np.percentile(h, 95)))
    print("apparent floor tilt: pitch median %+.2f deg (p5..p95 %+.2f..%+.2f), roll median %+.2f deg"
          % (np.median(pitch), np.percentile(pitch, 5), np.percentile(pitch, 95), np.median(roll)))


if __name__ == "__main__":
    main()
