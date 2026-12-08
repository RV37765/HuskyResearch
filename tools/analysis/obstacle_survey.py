"""How many points fall inside candidate obstacle boxes during ordinary driving?

For each bag, counts the points inside three versions of the forward obstacle box (safety.py uses the
first) in every scan, and reports the maximum, how many scans reach 5 / 20 / 50 points, and the nearest
in-path point. Use it to check that walls and rows never trip the stop before changing the box. On the
2026-10-28 hallway runs (2,968 scans) the current box never held more than three points.

usage (ROS Noetic sourced): python3 obstacle_survey.py [<bag> ...]     (default: run1.bag and run2.bag in $HUSKY_BAGS)
"""
import argparse
import os
import sys

import numpy as np
import rosbag

from _paths import BAGS, SCRIPTS

sys.path.insert(0, SCRIPTS)
from frame_utils import apply_rigid, chain_to_target, cloud_xyz, rigid_from_transform_msg  # noqa: E402

BOXES = {"x0.3-1.5 |y|<0.435 z0.05-1.2": (0.3, 1.5, 0.435, 0.05, 1.2),
         "x0.3-1.0 |y|<0.435 z0.05-1.2": (0.3, 1.0, 0.435, 0.05, 1.2),
         "x0.3-2.0 |y|<0.435 z0.05-1.2": (0.3, 2.0, 0.435, 0.05, 1.2)}


def survey(path):
    bag = rosbag.Bag(path)
    t0 = bag.get_start_time()
    tfs = {}
    for _, m, _ in bag.read_messages(topics=["/tf_static"]):
        for ts in m.transforms:
            R, t = rigid_from_transform_msg(ts.transform)
            tfs[ts.child_frame_id] = (ts.header.frame_id, R, t)
    R, t = chain_to_target(tfs, "velodyne", "base_link")
    counts = {k: [] for k in BOXES}
    times, nearest = [], []
    for _, m, tt in bag.read_messages(topics=["/velodyne_points"]):
        p = apply_rigid(cloud_xyz(m), R, t)
        times.append(tt.to_sec() - t0)
        for k, (x0, x1, w, z0, z1) in BOXES.items():
            s = (p[:, 0] >= x0) & (p[:, 0] <= x1) & (np.abs(p[:, 1]) <= w) & (p[:, 2] >= z0) & (p[:, 2] <= z1)
            counts[k].append(int(s.sum()))
        fwd = p[(np.abs(p[:, 1]) <= 0.435) & (p[:, 2] >= 0.05) & (p[:, 2] <= 1.2) & (p[:, 0] > 0)]
        nearest.append(fwd[:, 0].min() if len(fwd) else np.inf)
    bag.close()
    times = np.array(times)
    print("\n=== %s (%d scans, %.0f s) ===" % (os.path.basename(path), len(times), times[-1]))
    for k, c in counts.items():
        c = np.array(c)
        hot = times[c >= 20]
        print("  %-30s max %5d | scans >=5: %4d  >=20: %4d  >=50: %4d | times with >=20: %s"
              % (k, c.max(), (c >= 5).sum(), (c >= 20).sum(), (c >= 50).sum(),
                 ("%.1f-%.1f s" % (hot.min(), hot.max())) if len(hot) else "never"))
    nearest = np.array(nearest)
    finite = nearest[np.isfinite(nearest)]
    if finite.size:
        print("  nearest in-path point: min %.2f m, 5th pct %.2f m, median %.2f m; closest-approach times: %s"
              % (finite.min(), np.percentile(finite, 5), np.median(finite),
                 np.round(times[np.argsort(nearest)[:5]], 1).tolist()))


def main():
    ap = argparse.ArgumentParser(description="Count points inside candidate obstacle boxes.")
    ap.add_argument("bags", nargs="*", default=[os.path.join(BAGS, "run1.bag"), os.path.join(BAGS, "run2.bag")])
    for path in ap.parse_args().bags:
        survey(path)


if __name__ == "__main__":
    main()
