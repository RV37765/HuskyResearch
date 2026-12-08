"""Gain-sweep predictions in a closed-loop hallway simulation, using the current code path.

RowLineFit with the real hallway config + apply_baseline_gate + steering_command
+ step_state, driving a unicycle robot between two synthetic walls. Each run
starts 0.30 m off center. Cases:
  ideal   -- perfect actuation
  real-ish -- 0.3 s first-order lag on the angular rate, plus a constant
             0.009 rad/s yaw drift: a robot that pulls to one side. 0.009 is
             the drift that would explain run 2's +3.1 cm mean cross-track at
             k1 = 0.3 (steady state d = drift / k1). A hypothesis, not a measurement.
Linear model for reference (final report, eqs. 8-9): w_n = sqrt(v*k1), zeta = k2 / (2*sqrt(v*k1)).
Needs numpy + PyYAML, no ROS:   python gain_sweep_sim.py
"""
import math
import os
import sys

import numpy as np
import yaml

from _paths import SCRIPTS

sys.path.insert(0, SCRIPTS)
from row_line_fit import RowLineFit  # noqa: E402
from row_follower_state import (  # noqa: E402
    STATE_ACQUIRE, STATE_FOLLOWING, STATE_ROW_END, apply_baseline_gate, step_state, steering_command)
from sim_closed_loop import wall_scan, W, DT, FWD, CREEP  # noqa: E402

CFG_DIR = os.path.join(SCRIPTS, "..", "config")
SETTINGS = [("A baseline", 0.3, 0.3, 0.08), ("B", 0.6, 0.7, 0.15), ("C", 1.0, 0.9, 0.25), ("D underdamped", 1.0, 0.5, 0.25)]
CASES = [("ideal", 0.0, 0.0), ("real-ish", 0.009, 0.3)]


def hallway_config():
    cfg = {}
    for name in ("row_line_fit.yaml", "row_line_fit_hallway.yaml"):
        with open(os.path.join(CFG_DIR, name)) as f:
            cfg.update(yaml.safe_load(f) or {})
    return cfg


def run(kl, kh, ma, drift, lag, y0=0.30, seconds=60.0, seed=0):
    rng = np.random.default_rng(seed)
    rlf = RowLineFit(overrides=hallway_config(), seed=seed)
    x, y, th = 0.0, y0, 0.0
    state, streak, last, w_act = STATE_ACQUIRE, 0, 0.0, 0.0
    log = []
    for i in range(int(seconds / DT)):
        rlf.update(wall_scan(rng, x, y, th, 2.0), pose=(x, y, th))
        lf, rf = rlf.fit_lines()
        err, both = apply_baseline_gate(rlf.centerline_error((x, y, th)), lf["valid"] and rf["valid"], rlf.baseline_ok())
        ang, last = steering_command(err, last, kl, kh, ma)
        state, streak = step_state(state, lf["valid"] or rf["valid"], both, streak, rlf.window_size)
        v = 0.0 if state == STATE_ROW_END else (FWD if state == STATE_FOLLOWING else CREEP)
        cmd = 0.0 if state == STATE_ROW_END else ang
        w_act += (cmd - w_act) * (min(1.0, DT / lag) if lag > 0 else 1.0)
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        th += (w_act + (drift if v > 0 else 0.0)) * DT
        log.append((x, y, cmd, state, err["cross_track"] if err else None))
        if abs(y) > W - 0.35:
            return log, "HIT WALL"
        if state == STATE_ROW_END:
            return log, "false ROW_END"
    return log, ""


def metrics(log, y0, ma):
    xs = np.array([r[0] for r in log])
    ys = np.array([r[1] for r in log])
    cmds = np.array([abs(r[2]) for r in log if r[3] == STATE_FOLLOWING])
    hit = np.argmax(np.abs(ys) < 0.05) if np.any(np.abs(ys) < 0.05) else None
    over = 0.0
    if hit is not None:
        win = (xs >= xs[hit]) & (xs <= xs[hit] + 6.0)
        opp = ys[win][ys[win] * y0 < 0]
        over = float(np.abs(opp).max()) if opp.size else 0.0
    tail = ys[len(ys) // 2:]
    det = np.array([r[4] for r in log[len(log) // 2:] if r[4] is not None])
    return {
        "settle_m": float(xs[hit] - xs[0]) if hit is not None else float("nan"),
        "overshoot_cm": 100 * over,
        "tail_mean_cm": 100 * float(tail.mean()),
        "tail_p95_cm": 100 * float(np.percentile(np.abs(tail), 95)),
        "det_p95_cm": 100 * float(np.percentile(np.abs(det), 95)) if det.size else float("nan"),
        "effort": float(cmds.mean()) if cmds.size else float("nan"),
        "sat_pct": 100 * float(np.mean(cmds >= 0.999 * ma)) if cmds.size else float("nan"),
    }


def main():
    print("Gain-sweep predictions: start 0.30 m off center, 60 s at 0.20 m/s, hallway config, current code path")
    print("%-14s %-9s %6s %5s | %9s %9s %10s %9s %9s %8s %6s %s" % (
        "setting", "case", "zeta", "w_n", "settle_m", "overshoot", "tail mean", "tail p95", "det p95", "effort", "sat%", "note"))
    for name, kl, kh, ma in SETTINGS:
        zeta = kh / (2 * math.sqrt(FWD * kl))
        wn = math.sqrt(FWD * kl)
        for cname, drift, lag in CASES:
            log, note = run(kl, kh, ma, drift, lag)
            m = metrics(log, 0.30, ma)
            print("%-14s %-9s %6.2f %5.2f | %8.1fm %7.1fcm %8.1fcm %7.1fcm %7.1fcm %8.3f %5.0f%% %s" % (
                name, cname, zeta, wn, m["settle_m"], m["overshoot_cm"], m["tail_mean_cm"],
                m["tail_p95_cm"], m["det_p95_cm"], m["effort"], m["sat_pct"], note))
            sys.stdout.flush()


if __name__ == "__main__":
    main()
