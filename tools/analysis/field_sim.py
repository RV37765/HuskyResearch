"""Closed-loop synthetic cotton field: tests a config against plant-like rows.

World: rows of discrete plants along world x at y = +/- s/2 + k*s (several rows,
so the next rows over are present and must be ignored). Each plant is a canopy
blob: random points around the stem, lateral spread sigma_c, heights up to the
plant height, visible only where the VLP-16 geometry allows (sensor 0.51 m above
ground, +/-15 deg, 16 beams 2 deg apart). Plants are randomly missing (gaps);
one long gap tests false row ends; the field ends at x = row_len (true row end).
Odometry has slip noise. Everything is seeded and deterministic.
This is a stress test of mechanism + parameters, NOT a substitute for plant data.
Needs numpy, no ROS:   python field_sim.py
"""
import math, sys
from _paths import SCRIPTS
import numpy as np

sys.path.insert(0, SCRIPTS)
from row_line_fit import RowLineFit
from row_follower_state import (STATE_ACQUIRE, STATE_CREEPING, STATE_FOLLOWING, STATE_ROW_END,
                                apply_baseline_gate, step_state, steering_command)

DT = 1 / 9.9
H_SENSOR = 0.51          # sensor above ground
H_BASE = 0.125           # base_link above ground (measured 2026-10-29 from the real floor)
TAN15 = math.tan(math.radians(15))


def make_field(rng, spacing=0.914, row_len=20.0, plant_dx=0.25, height=0.7, canopy_sigma=0.10,
               missing=0.10, long_gap=(9.0, 10.5), n_rows=2):
    """Return list of plants (x, y, height, canopy_sigma). Rows at y = +/-s/2, +/-3s/2 ..."""
    plants = []
    ys = [s * spacing / 2 * k for k in (1, 3, 5)[:n_rows] for s in (1, -1)]
    for y in ys:
        for x in np.arange(-2.0, row_len, plant_dx):
            if rng.random() < missing or (long_gap and long_gap[0] <= x <= long_gap[1] and y > 0 and abs(y) < spacing):
                continue
            plants.append((x + rng.normal(0, 0.03), y + rng.normal(0, 0.02),
                           height * rng.uniform(0.8, 1.15), canopy_sigma * rng.uniform(0.7, 1.3)))
    return np.array(plants)


def scan(rng, plants, x, y, th, pts_per_plant=60):
    """Base_link points of plants visible from pose (x, y, th), with VLP-16 vertical-FOV culling."""
    c, s = math.cos(th), math.sin(th)
    dx, dy = plants[:, 0] - x, plants[:, 1] - y
    rx, ry = c * dx + s * dy, -s * dx + c * dy
    near = (rx > -0.5) & (rx < 6.0) & (np.abs(ry) < 3.0)
    out = []
    for (px, py, ph, sig), qx, qy in zip(plants[near], rx[near], ry[near]):
        n = pts_per_plant
        lx = qx + rng.normal(0, sig * 0.6, n)
        ly = qy + rng.normal(0, sig, n)                     # canopy spreads ACROSS the row more than along it
        hz = rng.uniform(0.05, ph, n)                       # height above ground
        d = np.hypot(lx, ly)
        vis = np.abs(hz - H_SENSOR) <= d * TAN15            # inside the +/-15 deg fan
        out.append(np.column_stack((lx[vis], ly[vis], hz[vis] - H_BASE)))
    # ground returns (flat ground) where the lower beams reach it
    gx = rng.uniform(1.9, 5.0, 800); gy = rng.uniform(-2.5, 2.5, 800)
    out.append(np.column_stack((gx, gy, np.full(800, -H_BASE) + rng.normal(0, 0.01, 800))))
    return np.vstack(out) if out else np.empty((0, 3))


def run(cfg, gains=(0.6, 0.6, 0.15), y0=0.05, th0_deg=2.0, seconds=110.0, seed=0, field_kw=None, slip=0.05):
    rng = np.random.default_rng(seed)
    field_kw = field_kw or {}
    plants = make_field(rng, **field_kw)
    row_len = field_kw.get("row_len", 20.0)
    rlf = RowLineFit(overrides=cfg, seed=0)
    x, y, th = 0.0, y0, math.radians(th0_deg)
    ox, oy, oth = x, y, th                                   # odometry estimate (drifts with slip)
    state, streak, last = STATE_ACQUIRE, 0, 0.0
    log = []
    for i in range(int(seconds / DT)):
        pts = scan(rng, plants, x, y, th)
        rlf.update(pts, pose=(ox, oy, oth))
        lf, rf = rlf.fit_lines()
        err, both = apply_baseline_gate(rlf.centerline_error((ox, oy, oth)), lf["valid"] and rf["valid"], rlf.baseline_ok())
        ang, last = steering_command(err, last, *gains)
        state, streak = step_state(state, lf["valid"] or rf["valid"], both, streak, rlf.window_size)
        v = 0.0 if state == STATE_ROW_END else (0.20 if state == STATE_FOLLOWING else 0.05)
        if state == STATE_ROW_END:
            ang = 0.0
        # true motion
        x += v * math.cos(th) * DT; y += v * math.sin(th) * DT; th += ang * DT
        # odometry: wheel slip scales the travelled distance by (1 - slip*noise)
        k = 1.0 - slip * abs(rng.normal(0, 1))
        ox += k * v * math.cos(oth) * DT; oy += k * v * math.sin(oth) * DT; oth += ang * DT * (1 + rng.normal(0, 0.02))
        log.append((x, y, th, state, rlf.last_debug.get("status")))
        if abs(y) > 0.457 - 0.335:                           # robot side reaches a stem line
            return {"result": "HIT ROW at x=%.1f" % x, "log": log, "row_len": row_len}
        if state == STATE_ROW_END:
            return {"result": "ROW_END at x=%.2f (row ends %.1f)" % (x, row_len), "log": log, "row_len": row_len}
    return {"result": "timeout at x=%.1f" % x, "log": log, "row_len": row_len}


def summarize(name, r):
    log = r["log"]; ys = np.array([e[1] for e in log]); xs = np.array([e[0] for e in log])
    fol = [e for e in log if e[3] == STATE_FOLLOWING]
    st = [e[4] for e in fol]
    in_gap = [e for e in log if 9.0 <= e[0] <= 10.5]
    gap_states = sorted(set(e[3] for e in in_gap))
    settled = ys[xs > 3.0] if np.any(xs > 3.0) else ys
    print("%-34s %-34s | |y| p95 %4.1f cm max %4.1f cm | both %3.0f%% one %3.0f%% none %3.0f%% | states in long gap: %s"
          % (name, r["result"], np.percentile(np.abs(settled), 95) * 100, np.abs(settled).max() * 100,
             100 * st.count("both") / max(len(st), 1), 100 * st.count("one_side") / max(len(st), 1),
             100 * st.count("none") / max(len(st), 1), gap_states))


if __name__ == "__main__":
    hallway = {"roi_y_abs_max": 2.0, "row_half_width": 1.22, "z_min": 0.20, "z_max": 1.20}
    field = {"roi_y_abs_max": 0.90, "row_half_width": 0.457, "ground_mode": "plane", "z_min": 0.08, "z_max": 1.30,
             "max_cluster_y_spread": 0.20, "ransac_inlier_thresh": 0.12, "min_cluster_separation_y": 0.30}
    for label, fk in (("mid-season 0.7 m, scatter 10 cm", {"height": 0.7, "canopy_sigma": 0.10}),
                      ("young 0.35 m, scatter 5 cm", {"height": 0.35, "canopy_sigma": 0.05}),
                      ("mature 1.2 m, scatter 15 cm", {"height": 1.2, "canopy_sigma": 0.15})):
        print("\n== %s ==" % label)
        summarize("hallway config", run(hallway, field_kw=fk))
        summarize("field draft, gains 0.6/0.6/0.15", run(field, field_kw=fk))
        summarize("field draft, gains 0.3/0.3/0.08", run(field, gains=(0.3, 0.3, 0.08), field_kw=fk))
