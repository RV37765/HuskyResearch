"""Check the forward obstacle stop offline by injecting a person-sized object into recorded scans.

The object (0.4 m wide, 0.05-1.2 m tall, only the surfaces the VLP-16's +/-15 deg fan can see) is added
`--dist` metres ahead for `--frames` scans starting at scan `--start`. The script runs safety.py's
ObstacleGate with its default thresholds and reports when the robot would have been held and released,
and whether anything else in the run would have triggered a stop. On the 2026-10-28 run2.bag it held
within 0.2 s and released 0.9 s after the object left.

usage (ROS Noetic sourced): python3 inject_person.py [<bag>] [--start 300] [--frames 40] [--dist 1.2]
"""
import argparse
import os
import sys

import numpy as np
import rosbag

from _paths import BAGS, SCRIPTS

sys.path.insert(0, SCRIPTS)
from frame_utils import apply_rigid, chain_to_target, cloud_xyz, rigid_from_transform_msg  # noqa: E402
import safety  # noqa: E402

SCAN_DT = 0.101   # s between VLP-16 scans at 9.9 Hz
SENSOR_Z = 0.38   # VLP-16 height above base_link, m


def main():
    ap = argparse.ArgumentParser(description="Inject a person into recorded scans and test the obstacle stop.")
    ap.add_argument("bag", nargs="?", default=os.path.join(BAGS, "run2.bag"))
    ap.add_argument("--start", type=int, default=300, help="scan at which the object appears")
    ap.add_argument("--frames", type=int, default=40, help="how many scans the object stays")
    ap.add_argument("--dist", type=float, default=1.2, help="distance ahead of base_link, m")
    args = ap.parse_args()

    bag = rosbag.Bag(args.bag)
    tfs = {}
    for _, m, _ in bag.read_messages(topics=["/tf_static"]):
        for ts in m.transforms:
            R, t = rigid_from_transform_msg(ts.transform)
            tfs[ts.child_frame_id] = (ts.header.frame_id, R, t)
    R, t = chain_to_target(tfs, "velodyne", "base_link")
    c = safety.DEFAULTS
    gate = safety.ObstacleGate(c["min_points"], c["trigger_scans"], c["clear_scans"])
    rng = np.random.default_rng(0)

    def person(dist):
        n = 600
        y = rng.uniform(-0.2, 0.2, n)
        z = rng.uniform(0.05, 1.2, n)
        visible = np.abs(z - SENSOR_Z) <= dist * np.tan(np.radians(15))
        return np.column_stack((np.full(visible.sum(), dist), y[visible], z[visible]))

    first, last = args.start - 40, args.start + args.frames + 40
    end = args.start + args.frames
    log = []
    for i, (_, m, _) in enumerate(bag.read_messages(topics=["/velodyne_points"])):
        if i >= last:
            break
        if i < first:
            continue
        p = apply_rigid(cloud_xyz(m), R, t)
        if args.start <= i < end:
            p = np.vstack((p, person(args.dist)))
        n = safety.points_in_path(p, c["x_min"], c["x_max"], c["half_width"], c["z_min"], c["z_max"])
        log.append((i, n, gate.update(n)))
    bag.close()

    blocked = [i for i, _, b in log if b]
    if not blocked:
        print("the object was never blocked: check --dist against the box (%.1f-%.1f m ahead)" % (c["x_min"], c["x_max"]))
        return
    first_block = blocked[0]
    first_clear = next((i for i, _, b in log if i > first_block and not b), None)
    print("object appears at scan %d -> BLOCKED at scan %d (%.1f s); most points in the box: %d"
          % (args.start, first_block, (first_block - args.start) * SCAN_DT, max(n for _, n, _ in log)))
    if first_clear is not None:
        print("object leaves at scan %d -> released at scan %d (%.1f s later)"
              % (end, first_clear, (first_clear - end) * SCAN_DT))
    print("any block outside the object window:",
          any(b for i, _, b in log if i < args.start or (first_clear is not None and i >= first_clear)))


if __name__ == "__main__":
    main()
