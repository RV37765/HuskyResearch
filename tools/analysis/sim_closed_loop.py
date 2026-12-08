"""Closed-loop hallway simulation: RowLineFit + row_follower_v3's steering law + unicycle dynamics.

Tests whether the steering law converges to the hallway center or oscillates/diverges,
under the CURRENT heading-term sign vs. a FLIPPED one, with and without y-mirroring
(the upside-down VLP-16 hypothesis). Perfect odometry -- isolates the controller.
Also provides wall_scan() for gain_sweep_sim.py. Needs numpy, no ROS:   python sim_closed_loop.py
"""
import math
from _paths import SCRIPTS
import sys

import numpy as np

sys.path.insert(0, SCRIPTS)
from row_line_fit import RowLineFit  # noqa: E402
from row_follower_state import STATE_ACQUIRE, STATE_FOLLOWING, STATE_CREEPING, STATE_ROW_END, step_state  # noqa: E402

DT = 1 / 9.9
FWD, CREEP = 0.20, 0.05
W = 1.15            # hallway half-width (measured ~1.1-1.25m on 2026-10-08)
Z_MID = 0.35


def wall_scan(rng, x, y, th, roi_y, n_per_wall=60, noise=0.01, mirror=False):
    """Dense wall returns for walls at world y=+W and y=-W, expressed in the robot frame."""
    pts = []
    for wy in (W, -W):
        wx = rng.uniform(x - 1.0, x + 6.0, n_per_wall)
        wyy = np.full(n_per_wall, wy) + rng.normal(0, noise, n_per_wall)
        dx, dy = wx - x, wyy - y
        c, s = math.cos(-th), math.sin(-th)
        rx = c * dx - s * dy
        ry = s * dx + c * dy
        keep = (rx >= 0.3) & (rx <= 5.0) & (np.abs(ry) <= roi_y)
        pts.append(np.column_stack((rx[keep], ry[keep], np.full(keep.sum(), Z_MID))))
    p = np.vstack(pts)
    if mirror:
        p[:, 1] *= -1.0   # upside-down sensor, 180deg roll, points NOT transformed to base_link
    return p


def run(k_lat, k_head, max_ang, heading_sign, mirror, spread_override=None,
        y0=0.15, th0=0.05, seconds=60.0, seed=0):
    rng = np.random.default_rng(seed)
    overrides = {"roi_y_abs_max": 2.0, "row_half_width": W}
    if spread_override is not None:
        overrides["max_cluster_y_spread"] = spread_override
    rlf = RowLineFit(overrides=overrides, seed=seed)
    x, y, th = 0.0, y0, th0
    state, streak, last_ang = STATE_ACQUIRE, 0, 0.0
    log = []
    for i in range(int(seconds / DT)):
        pts = wall_scan(rng, x, y, th, roi_y=2.0, mirror=mirror)
        rlf.update(pts, pose=(x, y, th))
        lf, rf = rlf.fit_lines()
        any_v, both_v = lf["valid"] or rf["valid"], lf["valid"] and rf["valid"]
        err = rlf.centerline_error((x, y, th))
        if err is None:
            last_ang *= 0.5
            ang = last_ang
        else:
            ang = -(k_lat * err["cross_track"] + heading_sign * k_head * err["heading_error"])
            ang = max(-max_ang, min(max_ang, ang))
            last_ang = ang
        state, streak = step_state(state, any_v, both_v, streak, rlf.window_size)
        if state == STATE_ROW_END:
            v, ang = 0.0, 0.0
        elif state == STATE_FOLLOWING:
            v = FWD
        else:
            v = CREEP
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        th += ang * DT
        log.append((i * DT, y, th, ang, state, err is not None))
        if abs(y) > W - 0.35:  # Husky half-width ~0.35m -> touching the wall
            log.append(("WALL", y, th, ang, state, False))
            break
    return log


def summarize(name, log):
    hit_wall = log[-1][0] == "WALL"
    data = [r for r in log if r[0] != "WALL"]
    t_end = data[-1][0]
    ys = np.array([r[1] for r in data])
    ths = np.array([r[2] for r in data])
    angs = np.array([r[3] for r in data])
    states = [r[4] for r in data]
    blind = sum(1 for r in data if not r[5])
    tail = ys[len(ys) // 2:] if len(ys) > 20 else ys
    sat = np.mean(np.isclose(np.abs(angs), np.abs(angs).max())) if len(angs) else 0
    sign_changes = int(np.sum(np.diff(np.sign(angs[np.abs(angs) > 1e-4])) != 0))
    follow_frac = states.count(STATE_FOLLOWING) / len(states)
    print(f"{name:52s} | {'HIT WALL @ %.1fs' % t_end if hit_wall else 'ran %.0fs' % t_end:>16s} "
          f"| final y={ys[-1]:+.3f} th={math.degrees(ths[-1]):+6.1f}deg "
          f"| tail RMS y={np.sqrt(np.mean(tail**2)):.3f} max|y|={np.abs(tail).max():.3f} "
          f"| FOLLOW {follow_frac*100:4.0f}% blind {blind:4d} "
          f"| ang sign flips {sign_changes:3d} final state {states[-1]}")


if __name__ == "__main__":
    configs = [
        ("live gains 0.3/0.3/0.08", 0.3, 0.3, 0.08),
        ("repo defaults 1.2/1.5/0.4", 1.2, 1.5, 0.4),
    ]
    for label, kl, kh, ma in configs:
        print(f"\n=== {label} ===")
        for mirror in (False, True):
            for hs, hs_name in ((+1, "CURRENT heading sign"), (-1, "FLIPPED heading sign")):
                log = run(kl, kh, ma, hs, mirror)
                summarize(f"{hs_name}, mirror={mirror}", log)
