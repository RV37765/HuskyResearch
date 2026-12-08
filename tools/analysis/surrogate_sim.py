"""Predictions for the first outdoor surrogate-row test (planned 2026-11-04).

Layout: two lines of objects (trash cans or cones) along world x, `spacing` apart,
one object every `dx` from x = 0 to x = 8 m (9 per line at dx = 1.0). The middle
object of the LEFT line is removed: a one-sided gap, the field version of the
hallway opening the robot "glided past" on 2026-11-03. Both lines end at x = 8 m:
the row end. The robot starts 1 m before the first objects.

What we want to know before driving it for real:
  * does it stay FOLLOWING through the one-sided gap (it should),
  * where does ROW_END stop it relative to the last objects (x = 8),
  * how close does it come to the objects (clearance), at the two gain settings.

Same closed loop and sensor model as field_sim.py (VLP-16 vertical FOV, ground
returns, odometry slip). A stress test of the logic, not a substitute for the run.

2026-11-06: added the forward obstacle stop (safety.py), which the 11-04 runs
left out. Its box (0.3-1.5 m ahead, |y| <= 0.435 m) is checked geometrically:
a can whose surface enters the box returns far more than min_points (a 1 cm
sliver at 1 m is ~3 points/ring x ~12 rings), so "surface inside the box for
trigger_scans scans" = a stop. The real node then zeroes BOTH linear and angular,
so a can stuck in the box holds the robot until someone steps in: run over.
`python surrogate_sim.py today` runs the three layouts planned for 2026-11-06 (cans 1.6 m and
1.4 m apart, cones 1.4 m apart) with that day's launch values (row_half_width = spacing/2,
roi = spacing/2 + 0.6, z_min 0.20) and the obstacle stop modeled. Plain `python surrogate_sim.py`
compares two gain settings. Planning rule that came out of it: keep about 1.2 m between the facing
sides of opposite objects. Needs numpy, no ROS.
"""
import math
import sys

import numpy as np

from _paths import SCRIPTS
from field_sim import DT, scan

sys.path.insert(0, SCRIPTS)
from row_line_fit import RowLineFit  # noqa: E402
from row_follower_state import (  # noqa: E402
    STATE_FOLLOWING, STATE_ROW_END, STATE_ACQUIRE, apply_baseline_gate, step_state, steering_command)
from safety import DEFAULTS as BOX  # noqa: E402

ROBOT_HALF = 0.335       # Husky half-width, m
END_X = 8.0              # both lines end here


def surface_in_box(objs, x, y, th, radius):
    """True if any object's circular surface (radius) overlaps the obstacle box, robot frame."""
    c, s = math.cos(th), math.sin(th)
    dx, dy = objs[:, 0] - x, objs[:, 1] - y
    rx, ry = c * dx + s * dy, -s * dx + c * dy
    qx = np.clip(rx, BOX["x_min"], BOX["x_max"])
    qy = np.clip(ry, -BOX["half_width"], BOX["half_width"])
    return bool(np.any(np.hypot(rx - qx, ry - qy) < radius))


def make_rows(rng, spacing, dx, height, radius, gap_x=4.0):
    objs = []
    for y in (spacing / 2, -spacing / 2):
        for x in np.arange(0.0, END_X + 1e-9, dx):
            if y > 0 and abs(x - gap_x) < dx / 2:
                continue                                    # the one-sided gap
            objs.append((x + rng.normal(0, 0.02), y + rng.normal(0, 0.02), height, radius / 2))
    return np.array(objs)


def run(spacing=1.4, dx=1.0, height=0.7, radius=0.2, gains=(0.3, 0.3, 0.08), y0=0.05, th0_deg=2.0, seed=0,
        z_min=0.08, obstacle=False):
    rng = np.random.default_rng(seed)
    objs = make_rows(rng, spacing, dx, height, radius)
    cfg = {"roi_y_abs_max": spacing / 2 + 0.6, "row_half_width": spacing / 2, "ground_mode": "plane",
           "z_min": z_min, "z_max": 1.30, "max_cluster_y_spread": 0.20, "ransac_inlier_thresh": 0.12,
           "min_cluster_separation_y": 0.30}
    rlf = RowLineFit(overrides=cfg, seed=0)
    x, y, th = -1.0, y0, math.radians(th0_deg)
    ox, oy, oth = x, y, th
    state, streak, last = STATE_ACQUIRE, 0, 0.0
    clear = spacing / 2 - radius - ROBOT_HALF             # room between robot side and object surface when centered
    log = []
    box_hits = 0
    for i in range(int(90.0 / DT)):
        pts = scan(rng, objs, x, y, th)
        if obstacle and state != STATE_ROW_END:
            box_hits = box_hits + 1 if surface_in_box(objs, x, y, th, radius) else 0
            if box_hits >= BOX["trigger_scans"]:
                log.append((x, y, state))
                return "OBSTACLE STOP beside a can at x=%.1f" % x, log, clear
        rlf.update(pts, pose=(ox, oy, oth))
        lf, rf = rlf.fit_lines()
        err, both = apply_baseline_gate(rlf.centerline_error((ox, oy, oth)), lf["valid"] and rf["valid"], rlf.baseline_ok())
        ang, last = steering_command(err, last, *gains)
        state, streak = step_state(state, lf["valid"] or rf["valid"], both, streak, rlf.window_size)
        v = 0.0 if state == STATE_ROW_END else (0.20 if state == STATE_FOLLOWING else 0.05)
        if state == STATE_ROW_END:
            ang = 0.0
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        th += ang * DT
        k = 1.0 - 0.05 * abs(rng.normal(0, 1))
        ox += k * v * math.cos(oth) * DT
        oy += k * v * math.sin(oth) * DT
        oth += ang * DT * (1 + rng.normal(0, 0.02))
        log.append((x, y, state))
        if abs(y) > clear and 0.0 <= x <= END_X:
            return "HIT an object at x=%.1f" % x, log, clear
        if state == STATE_ROW_END:
            return "ROW_END at x=%.2f (%+.2f m from the last objects)" % (x, x - END_X), log, clear
    return "never stopped (x=%.1f)" % x, log, clear


def summarize(label, result, log, clear):
    ys = np.array([e[1] for e in log if 0.0 <= e[0] <= END_X])
    gap_states = sorted(set(e[2] for e in log if 3.0 <= e[0] <= 5.0))
    print("  %-30s %-44s | |y| p95 %4.1f cm, max %4.1f cm (clearance %2.0f cm) | states in gap %s"
          % (label, result, 100 * np.percentile(np.abs(ys), 95) if ys.size else float("nan"),
             100 * np.abs(ys).max() if ys.size else float("nan"), 100 * clear, gap_states))


TODAY = {   # 2026-11-06 outdoor layouts, launch defaults (gains 0.3/0.3/0.08), obstacle stop on
    "cans1.6": ("trash cans 0.4 m wide, 1.6 m apart", dict(height=0.7, radius=0.2, spacing=1.6)),
    "cans1.4": ("trash cans 0.4 m wide, 1.4 m apart", dict(height=0.7, radius=0.2, spacing=1.4)),
    "cones1.4": ("cones 0.3 m wide, 1.4 m apart", dict(height=0.45, radius=0.15, spacing=1.4)),
}

if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "today":
    for key in sys.argv[2:] or list(TODAY):
        name, kw = TODAY[key]
        print("\n== %s, obstacle stop ON, z_min 0.20, left-line gap at x=4, end at x=8 ==" % name, flush=True)
        for seed in range(6):
            summarize("seed %d" % seed, *run(seed=seed, z_min=0.20, obstacle=True, **kw))
            sys.stdout.flush()
elif __name__ == "__main__":
    for name, kw in (("trash cans 0.7 m, 1.4 m apart", dict(height=0.7, radius=0.2, spacing=1.4)),
                     ("trash cans 0.7 m, 1.2 m apart", dict(height=0.7, radius=0.2, spacing=1.2)),
                     ("cones 0.45 m, 1.4 m apart", dict(height=0.45, radius=0.15, spacing=1.4))):
        print("\n== %s, one object per 1.0 m, left-line gap at x=4, both lines end at x=8 ==" % name)
        for glabel, g in (("gains 0.3/0.3/0.08", (0.3, 0.3, 0.08)), ("gains 0.6/0.7/0.15", (0.6, 0.7, 0.15))):
            for seed in (0, 1):
                summarize("%s, seed %d" % (glabel, seed), *run(gains=g, seed=seed, **kw))
