"""Draw the documentation diagrams (docs/diagrams/*.png) with matplotlib.

    python docs/diagrams/make_diagrams.py          (needs numpy + matplotlib; writes next to this file)

The figures that show real data (real_scan.png, real_line_fit.png, real_row_end.png, ...) come from the
Fall 2026 final report and are not regenerated here.
"""
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle  # noqa: E402

OUT = Path(__file__).resolve().parent
RED, BLUE, INK, GREY, YEL, GREEN, ORANGE = "#C8102E", "#2F6DB5", "#1A1A1A", "#8C8C8C", "#F2C230", "#3A8F3A", "#E07B00"
FILL_BLUE, FILL_GREY, FILL_YEL, FILL_GREEN, FILL_RED = "#EAF1FA", "#F4F4F4", "#FFF6E0", "#EEF6EE", "#FBECEE"
plt.rcParams.update({"font.family": "Arial", "font.size": 9})


def save(fig, name):
    fig.savefig(OUT / name, dpi=170, bbox_inches="tight", pad_inches=0.08, facecolor="white")
    plt.close(fig)
    print("wrote", name)


def canvas(w, h, xmax, ymax):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set(xlim=(0, xmax), ylim=(0, ymax))
    ax.set_aspect("equal")
    ax.axis("off")
    return fig, ax


def box(ax, x, y, w, h, title=None, body=None, fc="white", ec="#666666", lw=0.9, title_fs=10, body_fs=8.3,
        title_color=INK, radius=0.08, align="center", z=2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=%g" % radius, fc=fc, ec=ec,
                                lw=lw, zorder=z))
    cx = x + w / 2 if align == "center" else x + 0.12
    ha = "center" if align == "center" else "left"
    if title and body:
        ax.text(cx, y + h - 0.2, title, ha=ha, va="top", fontsize=title_fs, fontweight="bold", color=title_color,
                zorder=z + 1)
        ax.text(cx, y + h - 0.2 - 0.30 * title_fs / 10, body, ha=ha, va="top", fontsize=body_fs, color="#333333",
                zorder=z + 1, linespacing=1.35)
    elif title:
        ax.text(cx, y + h / 2, title, ha=ha, va="center", fontsize=title_fs, fontweight="bold", color=title_color,
                zorder=z + 1)


def arrow(ax, p0, p1, color="#444444", lw=1.0, style="-|>", text=None, toff=(0, 0.12), fs=7.8, ha="center",
          rad=0.0, z=1):
    ax.annotate("", xy=p1, xytext=p0, arrowprops=dict(arrowstyle=style, color=color, lw=lw, mutation_scale=10,
                                                      shrinkA=0, shrinkB=0,
                                                      connectionstyle="arc3,rad=%g" % rad), zorder=z)
    if text:
        ax.text((p0[0] + p1[0]) / 2 + toff[0], (p0[1] + p1[1]) / 2 + toff[1], text, ha=ha, va="center",
                fontsize=fs, color="#333333", zorder=z + 2)


def robot_icon(ax, x, y, th=0.0, s=1.0, z=5, alpha=1.0):
    r = Rectangle((-0.35 * s, -0.24 * s), 0.7 * s, 0.48 * s, fc=YEL, ec=INK, lw=0.8, zorder=z, alpha=alpha)
    r.set_transform(matplotlib.transforms.Affine2D().rotate(th).translate(x, y) + ax.transData)
    ax.add_patch(r)
    ax.annotate("", xy=(x + 0.6 * s * math.cos(th), y + 0.6 * s * math.sin(th)), xytext=(x, y),
                arrowprops=dict(arrowstyle="-|>", color=INK, lw=0.9, mutation_scale=8), zorder=z + 1)


# ------------------------------------------------------------------ 1. beginner overview
def overview_beginner():
    fig, ax = canvas(12.5, 7.0, 12.5, 7.0)
    ax.text(0.15, 6.8, "How the Husky drives itself down a row", fontsize=15, fontweight="bold", va="top")
    ax.text(0.15, 6.38, "Six steps repeat about 10 times per second. Each step is a small, testable piece of Python.",
            fontsize=9.5, color="#444444", va="top")
    W, H = 3.85, 2.55
    xs = [0.15, 4.32, 8.49]
    ys = [3.35, 0.55]
    cards = [
        ("1  Look", "A spinning laser (VLP-16 LiDAR) measures\nabout 29,000 distances per turn,\n10 turns a second."),
        ("2  Keep the row-height points", "Drop the floor, the ceiling and anything\nbehind the robot. What is left is the\nrows (in the hallway: the walls)."),
        ("3  Split left from right", "Sort the remaining dots into a left pile\nand a right pile (k-means), then check\nthat each pile really looks like one row."),
        ("4  Draw a line along each row", "Remember the last 1.5 s of row centers\nand fit the straight line most of them\nagree with (RANSAC). Outliers are ignored."),
        ("5  Steer to the middle", "Measure how far off the middle the robot\nis and how crooked it is, then turn\ngently to fix both."),
        ("6  Decide", "Both rows seen: drive. One row: a gap,\nkeep going. No rows for 1.5 s: the row\nhas ended, so stop."),
    ]
    k = 0
    for y in ys:
        for x in xs:
            title, body = cards[k]
            box(ax, x, y, W, H, fc=FILL_BLUE if k % 2 == 0 else "white", ec="#7A9CC6")
            ax.text(x + 0.15, y + H - 0.18, title, fontsize=11, fontweight="bold", va="top")
            ax.text(x + 0.15, y + H - 0.62, body, fontsize=8.6, va="top", color="#333333", linespacing=1.4)
            pic(ax, k, x + 2.95, y + 0.62)
            k += 1
    for i in range(2):
        arrow(ax, (xs[i] + W + 0.02, ys[0] + H / 2), (xs[i + 1] - 0.02, ys[0] + H / 2), lw=1.4)
        arrow(ax, (xs[i] + W + 0.02, ys[1] + H / 2), (xs[i + 1] - 0.02, ys[1] + H / 2), lw=1.4)
    ymid = (ys[0] + ys[1] + H) / 2
    ax.plot([xs[2] + W / 2, xs[2] + W / 2, xs[0] + W / 2], [ys[0] - 0.01, ymid, ymid], color="#444444", lw=1.4)
    arrow(ax, (xs[0] + W / 2, ymid), (xs[0] + W / 2, ys[1] + H + 0.01), lw=1.4)
    ax.add_patch(FancyBboxPatch((0.15, 0.0), 12.2, 0.42, boxstyle="round,pad=0,rounding_size=0.06", fc=FILL_RED,
                                ec=RED, lw=0.8))
    ax.text(6.25, 0.21, "Always on top:  obstacle in the path  →  hold     |     laser data stops  →  stop     |"
            "     PS4 joystick (L1 + left stick)  →  the operator wins", ha="center", va="center", fontsize=9.2,
            color=RED, fontweight="bold")
    save(fig, "overview_beginner.png")


def pic(ax, k, cx, cy):
    """Small pictogram for card k, centered near (cx, cy)."""
    if k == 0:                      # spinning lidar
        ax.add_patch(Rectangle((cx - 0.18, cy - 0.25), 0.36, 0.5, fc="#BBBBBB", ec=INK, lw=0.7, zorder=4))
        for a in np.linspace(0, 2 * math.pi, 14, endpoint=False):
            ax.plot([cx + 0.25 * math.cos(a), cx + 0.62 * math.cos(a)], [cy + 0.25 * math.sin(a), cy + 0.62 * math.sin(a)],
                    color=RED, lw=0.7, alpha=0.7, zorder=3)
    elif k == 1:                    # height band
        rng = np.random.default_rng(1)
        px, py = rng.uniform(-0.6, 0.6, 70), rng.uniform(-0.5, 0.5, 70)
        keep = np.abs(py) < 0.2
        ax.scatter(cx + px[~keep], cy + py[~keep], s=3, c="#CCCCCC", zorder=3)
        ax.scatter(cx + px[keep], cy + py[keep], s=5, c=INK, zorder=4)
        for yy in (-0.2, 0.2):
            ax.plot([cx - 0.65, cx + 0.65], [cy + yy, cy + yy], color=BLUE, lw=0.8, ls="--", zorder=4)
    elif k == 2:                    # left / right piles
        rng = np.random.default_rng(2)
        ax.scatter(cx + rng.uniform(-0.6, 0.6, 25), cy + 0.32 + rng.normal(0, 0.04, 25), s=6, c=RED, zorder=4)
        ax.scatter(cx + rng.uniform(-0.6, 0.6, 25), cy - 0.32 + rng.normal(0, 0.04, 25), s=6, c=BLUE, zorder=4)
    elif k == 3:                    # line fit with outlier
        xx = np.linspace(-0.6, 0.6, 9)
        ax.scatter(cx + xx, cy + 0.12 * xx + np.random.default_rng(3).normal(0, 0.03, 9), s=8, c=RED, zorder=4)
        ax.plot([cx - 0.7, cx + 0.7], [cy - 0.084, cy + 0.084], color=RED, lw=1.2, zorder=3)
        ax.scatter([cx + 0.1], [cy + 0.38], s=12, facecolors="white", edgecolors=GREY, zorder=4)
        ax.plot([cx + 0.03, cx + 0.17], [cy + 0.31, cy + 0.45], color=GREY, lw=0.8, zorder=5)
        ax.plot([cx + 0.03, cx + 0.17], [cy + 0.45, cy + 0.31], color=GREY, lw=0.8, zorder=5)
    elif k == 4:                    # steer to the middle
        for yy, col in ((0.42, RED), (-0.42, BLUE)):
            ax.plot([cx - 0.7, cx + 0.7], [cy + yy, cy + yy], color=col, lw=1.2, zorder=3)
        ax.plot([cx - 0.7, cx + 0.7], [cy, cy], color=INK, lw=0.8, ls="--", zorder=3)
        robot_icon(ax, cx - 0.25, cy + 0.18, th=-0.35, s=0.6)
    elif k == 5:                    # three decisions
        for i, (col, lab) in enumerate(((GREEN, "drive"), (ORANGE, "gap: go on"), (RED, "row end: stop"))):
            ax.add_patch(Circle((cx - 0.45, cy + 0.38 - i * 0.36), 0.11, fc=col, ec="none", zorder=4))
            ax.text(cx - 0.28, cy + 0.38 - i * 0.36, lab, fontsize=7.6, va="center", zorder=4)


# ------------------------------------------------------------------ 2. how the lidar sees
def lidar_basics():
    fig = plt.figure(figsize=(12.5, 4.9))
    ax = fig.add_axes([0.01, 0.13, 0.55, 0.85])
    ax2 = fig.add_axes([0.585, 0.13, 0.405, 0.85])
    # (a) side view
    H = 0.51
    ax.set(xlim=(-1.0, 6.2), ylim=(-0.22, 2.32))
    ax.set_aspect("equal")
    ax.axis("off")
    ax.add_patch(Rectangle((-1.0, 0.08), 7.2, 1.22, fc=FILL_GREEN, ec="none", zorder=0))
    ax.plot([-1.0, 6.2], [0, 0], color="#555555", lw=1.2)
    ax.add_patch(Rectangle((-0.5, 0.07), 0.99, 0.32, fc=YEL, ec=INK, lw=0.8, zorder=4))
    ax.add_patch(Circle((-0.3, 0.07), 0.07, fc="#444444", zorder=5))
    ax.add_patch(Circle((0.3, 0.07), 0.07, fc="#444444", zorder=5))
    ax.add_patch(Rectangle((-0.05, 0.39), 0.1, 0.07, fc="#999999", ec=INK, lw=0.6, zorder=4))
    ax.add_patch(Rectangle((-0.06, 0.46), 0.12, 0.1, fc="#BBBBBB", ec=INK, lw=0.6, zorder=5))
    px0, ph = 2.85, 0.7                                   # plant front face and height
    ax.add_patch(Polygon([[2.85, 0], [3.15, 0], [3.25, 0.7], [2.75, 0.7]], closed=True, fc="#7FB77E", ec=GREEN,
                         lw=0.7, zorder=4, alpha=0.95))
    for deg in range(-15, 16, 2):
        a = math.radians(deg)
        ys = H + px0 * math.tan(a)                         # height of the beam at the plant's face
        if 0.0 <= ys <= ph:
            xe, ye, dot = px0, ys, GREEN                   # stops on the plant
        elif deg < 0 and H / math.tan(-a) < 6.0:
            xe, ye, dot = H / math.tan(-a), 0.0, RED       # stops on the ground
        else:
            xe, ye, dot = 6.0, H + 6.0 * math.tan(a), None
        ax.plot([0, xe], [H, ye], color=RED, lw=0.55, alpha=0.8, zorder=3)
        if dot:
            ax.plot([xe], [ye], marker="o", ms=2.6, color=dot, zorder=5)
    ax.text(3.0, 0.78, "plant, 0.7 m", ha="center", fontsize=8, color=GREEN)
    ax.text(1.9, -0.13, "lowest beam meets the ground 1.9 m ahead", ha="left", va="center", fontsize=8, color=RED)
    ax.text(-0.95, 0.66, "VLP-16, 0.51 m up,\nmounted upside down", fontsize=8.5, va="bottom")
    ax.text(5.15, 2.04, "+15°", fontsize=8, color=RED)
    ax.text(-0.95, 1.43, "field slice: 0.08–1.30 m above the ground", fontsize=8, color=GREEN, va="bottom")
    ax.text(-0.95, 2.3, "(a) Side view: 16 beams, 2° apart, from −15° to +15°", fontsize=10,
            fontweight="bold", va="top")
    # (b) top view
    ax2.set(xlim=(-1.4, 5.6), ylim=(-2.55, 2.75))
    ax2.set_aspect("equal")
    ax2.axis("off")
    for rr in (1.90, 2.21, 2.62, 3.22, 4.16):
        t = np.linspace(-math.pi / 2.2, math.pi / 2.2, 120)
        ax2.plot(rr * np.cos(t), rr * np.sin(t), color="#BBBBBB", lw=0.7, ls=":", zorder=1)
    rng = np.random.default_rng(4)
    for y0, col in ((1.15, RED), (-1.15, BLUE)):
        xx = rng.uniform(-1.2, 5.4, 160)
        ax2.scatter(xx, y0 + rng.normal(0, 0.015, 160), s=2, c=col, zorder=3)
    ax2.add_patch(Rectangle((0.3, -2.0), 4.7, 4.0, fill=False, ls="--", lw=0.9, ec="#555555", zorder=2))
    ax2.text(5.0, 2.06, "kept: 0.3–5 m ahead, ±2 m (hallway)", ha="right", va="bottom", fontsize=8)
    ax2.text(-1.2, 1.32, "left wall / row", fontsize=8, color=RED)
    ax2.text(-1.2, -1.42, "right wall / row", fontsize=8, color=BLUE, va="top")
    robot_icon(ax2, 0, 0, s=1.1)
    ax2.text(-1.35, 2.72, "(b) Top view: one turn = 1,800 angles × 16 beams", fontsize=10, fontweight="bold",
             va="top")
    ax2.text(2.0, -2.35, "dotted arcs: where the downward beams hit the floor", ha="center", fontsize=8,
             color="#777777")
    fig.text(0.01, 0.025, "Each pulse of 903 nm laser light bounces back and the sensor times the round trip "
             "(6.7 ns per metre of distance): about 300,000 distance + intensity readings per second, sent over "
             "Ethernet as UDP packets\nand turned into a 3D point cloud on /velodyne_points (~28,800 points, 9.9 times "
             "per second). Upside down, the beam order is flipped but the fan is the same; the 180° roll in the "
             "robot's transform undoes the mirroring.", fontsize=8.6, color="#333333", va="bottom", linespacing=1.4)
    save(fig, "lidar_basics.png")


# ------------------------------------------------------------------ 3. technical architecture
def architecture_technical():
    fig, ax = canvas(14.0, 9.0, 14.0, 9.0)
    ax.text(0.1, 8.95, "Technical architecture: ROS graph, the row_follower_v3 node, and the offline path",
            fontsize=13, fontweight="bold", va="top")
    for x, label in ((0.95, "HARDWARE"), (3.65, "CLEARPATH BRINGUP (starts at boot)"), (8.55, "THIS REPOSITORY"),
                     (12.87, "MOTION AND OFFLINE")):
        ax.text(x, 8.35, label, ha="center", fontsize=9, fontweight="bold", color=GREY)

    def driver(y, name, sub, sub2=None, h=0.75):
        box(ax, 2.25, y, 2.8, h, fc="white")
        ax.text(3.65, y + h - 0.25, name, ha="center", fontsize=8.6, fontweight="bold")
        ax.text(3.65, y + h - 0.53, sub, ha="center", fontsize=7.8, color=BLUE if sub.startswith("/") else "#333333")
        if sub2:
            ax.text(3.65, y + h - 0.78, sub2, ha="center", fontsize=7.8, color=BLUE)

    # bringup column (top to bottom) and the hardware feeding it
    driver(7.3, "robot_state_publisher (URDF)", "/tf_static: velodyne 0.38 m above base_link,", h=0.85)
    ax.text(3.65, 7.38, "rolled 180° (mounted upside down)", ha="center", fontsize=7.8)
    rows = [(6.15, "VLP-16 LiDAR", "velodyne driver + pointcloud", "/velodyne_points  (PointCloud2)"),
            (4.95, "UM7 IMU", "um7_driver", "/imu/data  (yaw rate)"),
            (3.75, "Wheel encoders", "husky_base + velocity controller", "/husky_velocity_controller/odom")]
    for y, hw, name, topic in rows:
        box(ax, 0.1, y, 1.7, 0.75, hw, fc=FILL_GREY)
        driver(y, name, topic)
        arrow(ax, (1.8, y + 0.375), (2.25, y + 0.375))
    driver(2.35, "ekf_localization (robot_localization)", "fuses wheel odometry + UM7 yaw rate", "/odometry/filtered",
           h=1.0)
    arrow(ax, (3.65, 3.75), (3.65, 3.35), lw=0.9)                                   # wheel odom -> EKF
    ax.plot([2.25, 2.08, 2.08], [5.15, 5.15, 2.85], color="#888888", lw=0.9)          # imu -> EKF (left side)
    arrow(ax, (2.08, 2.85), (2.25, 2.85), color="#888888", lw=0.9)
    box(ax, 0.1, 0.1, 1.7, 0.75, "PS4 controller", fc=FILL_GREY)
    driver(0.1, "ds4drv → joy → teleop_twist_joy", "/joy_teleop/cmd_vel")
    arrow(ax, (1.8, 0.475), (2.25, 0.475))

    # the node
    ax.add_patch(FancyBboxPatch((5.6, 1.0), 5.9, 7.05, boxstyle="round,pad=0,rounding_size=0.12", fc="#F7FAFD",
                                ec=BLUE, lw=1.3, zorder=1))
    ax.text(8.55, 7.8, "row_follower_v3 node  (row_follower_v3.launch)", ha="center", fontsize=10.5,
            fontweight="bold", color=BLUE)
    mods = [("frame_utils.py", "TF chain from /tf_static; every point into base_link", 6.45),
            ("row_line_fit.py", "slice → k-means → shape checks → centroids\n"
             "→ 15-scan buffers → RANSAC lines → center line", 5.2),
            ("odom_drift.py", "learns the gyro bias while parked; the corrected\npose places the centroids", 3.95),
            ("row_follower_state.py", "steering law + ACQUIRE / FOLLOWING /\nCREEPING / ROW_END state machine", 2.7),
            ("safety.py", "forward obstacle box, debounced hold / release", 1.5)]
    for name, body, y in mods:
        box(ax, 6.0, y, 5.1, 0.95, fc="white", ec="#7A9CC6")
        ax.text(6.15, y + 0.74, name, fontsize=9, fontweight="bold", va="center")
        ax.text(6.15, y + 0.34, body, fontsize=7.9, va="center", color="#333333", linespacing=1.3)
    for y0, y1 in ((6.45, 6.15), (5.2, 4.9), (3.95, 3.65), (2.7, 2.45)):
        arrow(ax, (8.55, y0), (8.55, y1), lw=0.9)
    ax.text(6.0, 1.12, "config: row_line_fit.yaml + row_line_fit_<env>.yaml (env:=hallway | field)", fontsize=7.4,
            color="#444444")
    # topic names are printed in the publishing boxes, so the arrows into the node stay unlabeled
    arrow(ax, (5.05, 7.72), (6.0, 7.05))
    arrow(ax, (5.05, 6.525), (6.0, 6.85))
    arrow(ax, (5.05, 2.85), (6.0, 4.3))
    ax.text(5.65, 0.72, "pause input: /row_follower_v3/pause (std_msgs/Bool)", fontsize=7.4, color="#444444")

    # motion column
    box(ax, 11.9, 1.4, 1.95, 1.75, fc=FILL_YEL, ec="#C9A227")
    ax.text(12.87, 2.9, "twist_mux", ha="center", fontsize=10, fontweight="bold")
    ax.text(12.87, 2.2, "joystick: priority 10\n/cmd_vel: priority 1\nsilent > 0.5 s → stop", ha="center",
            fontsize=7.8, linespacing=1.35)
    arrow(ax, (11.1, 3.1), (11.9, 2.75), text="/cmd_vel", toff=(0.0, 0.22), fs=7.8)
    box(ax, 11.9, 3.75, 1.95, 1.05, fc=FILL_GREY)
    ax.text(12.87, 4.5, "Husky motors", ha="center", fontsize=9.5, fontweight="bold")
    ax.text(12.87, 4.06, "/husky_velocity_\ncontroller/cmd_vel", ha="center", fontsize=7.4, color=BLUE)
    arrow(ax, (12.87, 3.15), (12.87, 3.75), lw=1.1)
    ax.plot([5.05, 13.35, 13.35], [0.475, 0.475, 1.4], color=ORANGE, lw=1.2)
    arrow(ax, (13.35, 1.2), (13.35, 1.4), color=ORANGE, lw=1.2)
    ax.text(9.6, 0.25, "operator override: /joy_teleop/cmd_vel wins over the node", fontsize=7.8, color=ORANGE,
            ha="center")
    box(ax, 11.75, 5.45, 2.2, 2.6, fc=FILL_GREEN, ec=GREEN)
    ax.text(12.85, 7.8, "Offline (no robot)", ha="center", fontsize=9, fontweight="bold", color=GREEN)
    ax.text(11.88, 7.45, "rosbag record\n→ replay_bag_log.py\n   (same modules)\n→ CSV → report_card.py\n\n"
            "unit tests and\ntools/analysis use the\nsame modules, no ROS", fontsize=7.6, va="top", linespacing=1.35)
    save(fig, "architecture_technical.png")


# ------------------------------------------------------------------ 4. scan to command
def scan_to_command():
    stages = [
        ("Fire", "VLP-16", "16 beams × 1,800 angles per turn, 9.9 turns/s (one scan every 101 ms)"),
        ("Receive", "velodyne driver", "UDP packets → PointCloud2 on /velodyne_points, ~28,800 points, sensor frame"),
        ("Transform", "frame_utils", "sensor → base_link: undo the upside-down mount (roll 180°), lift 0.38 m"),
        ("Slice", "row_line_fit", "keep 0.20–1.20 m high, 0.3–5.0 m ahead, |y| ≤ 2.0 m  →  ~6,700 points (hallway)"),
        ("Sample", "row_line_fit", "at most 1,500 points, fixed random seed (replays are repeatable)"),
        ("Split", "row_line_fit", "k-means, k = 2, forward axis scaled by 0.25  →  left / right clusters"),
        ("Check", "row_line_fit", "separation ≥ 0.30 m, thickness ≤ 0.12 m, coverage ≥ 60%  →  both / one / none"),
        ("Centroid", "row_line_fit", "one point per accepted row, about 1.45 m ahead of the robot"),
        ("Remember", "row_line_fit + odom_drift", "place it in the odom frame with the drift-corrected pose; keep 15 scans"),
        ("Fit", "row_line_fit", "RANSAC line per side: ≥ 4 centroids, ≥ 60% within 0.08 m, SVD refit"),
        ("Center line", "row_line_fit", "midway between the lines, or one line shifted by 1.15 m  →  "
         r"$x_t$, $h_e$"),
        ("Steer", "row_follower_state", r"$\omega = \mathrm{clip}(-(0.3\,x_t + 0.3\,h_e),\ \pm 0.08)$ rad/s; "
         "halved each scan with no line"),
        ("Decide", "row_follower_state + safety", "state → 0.20 / 0.05 / 0 m/s; obstacle, pause or dropout → hold"),
        ("Move", "twist_mux → motors", "/cmd_vel at priority 1; the joystick (priority 10) always wins"),
    ]
    n = len(stages)
    rowh = 0.62
    fig, ax = canvas(11.5, 0.9 + n * rowh + 0.6, 11.5, 0.9 + n * rowh + 0.6)
    top = 0.9 + n * rowh + 0.25
    ax.text(0.1, top + 0.3, "From laser pulse to wheel command: one scan, every 101 ms", fontsize=13, fontweight="bold",
            va="top")
    for i, (name, who, what) in enumerate(stages):
        y = top - 0.25 - (i + 1) * rowh
        col = FILL_GREY if i < 2 else (FILL_BLUE if i < 11 else (FILL_YEL if i < 13 else FILL_GREY))
        box(ax, 0.1, y + 0.06, 1.55, rowh - 0.12, name, fc=col, title_fs=9.5)
        ax.text(1.85, y + rowh / 2 + 0.11, who, fontsize=8, color=BLUE, va="center", fontweight="bold")
        ax.text(1.85, y + rowh / 2 - 0.13, what, fontsize=8.6, va="center")
        if i < n - 1:
            arrow(ax, (0.875, y + 0.06), (0.875, y - 0.06), lw=0.9)
    # timing bar
    y = 0.35
    ax.add_patch(Rectangle((0.1, y), 10.0, 0.28, fc="#E8E8E8", ec="none"))
    ax.add_patch(Rectangle((0.1, y), 10.0 * 0.38, 0.28, fc=BLUE, ec="none"))
    ax.text(0.2, y + 0.14, "processing on the robot: 33–43 ms", color="white", fontsize=8.4, va="center",
            fontweight="bold")
    ax.text(10.05, y + 0.14, "time to the next scan: 101 ms", ha="right", fontsize=8.4, va="center")
    save(fig, "scan_to_command.png")


# ------------------------------------------------------------------ 5. decision logic
def decision_logic():
    fig, ax = canvas(13.0, 7.4, 13.0, 7.4)
    ax.text(0.1, 7.3, "Decision logic: what is accepted as a row, and who controls the wheels", fontsize=13,
            fontweight="bold", va="top")
    # (a) flowchart
    ax.text(0.1, 6.75, "(a) Every scan: is this a row?", fontsize=10.5, fontweight="bold", va="top")
    def node(x, y, w, h, text, fc="white", ec="#666666", fs=8.4):
        box(ax, x, y, w, h, fc=fc, ec=ec)
        ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs, linespacing=1.3)
    node(0.2, 5.6, 2.6, 0.75, "k-means splits the slice\ninto two clusters", fc=FILL_BLUE)
    node(0.2, 4.35, 2.6, 0.85, "centers ≥ 0.30 m apart\nsideways?")
    node(3.4, 4.35, 2.9, 0.85, "each cluster: thin (MAD ≤ 0.12 m)\nand long (≥ 60% coverage)?")
    node(3.4, 5.6, 2.9, 0.75, "both pass → two rows", fc=FILL_GREEN, ec=GREEN)
    node(3.4, 3.15, 2.9, 0.75, "one passes → that row only\n(clutter on one side is OK)", fc=FILL_YEL, ec="#C9A227")
    node(0.2, 3.0, 2.6, 0.95, "test the whole slice\nas a single row\n(same checks)")
    node(0.2, 1.75, 2.6, 0.75, "passes → one row\nfails → no row this scan", fc=FILL_GREY)
    arrow(ax, (1.5, 5.6), (1.5, 5.2))
    arrow(ax, (2.8, 4.78), (3.4, 4.78), text="yes", toff=(0, 0.13))
    arrow(ax, (1.5, 4.35), (1.5, 3.95), text="no", toff=(0.2, 0))
    arrow(ax, (4.85, 5.2), (4.85, 5.6), text="both", toff=(0.3, 0))
    arrow(ax, (4.85, 4.35), (4.85, 3.9), text="one", toff=(0.27, 0))
    arrow(ax, (3.4, 4.5), (2.8, 3.6))
    ax.text(2.93, 4.28, "none", fontsize=7.8, color="#333333", ha="left", va="center")
    arrow(ax, (1.5, 3.0), (1.5, 2.5))
    box(ax, 0.2, 0.2, 6.1, 1.25, fc="white", ec="#7A9CC6")
    ax.text(0.35, 1.25, "Then, per side, over the last 15 scans (1.5 s):", fontsize=8.8, fontweight="bold", va="top")
    ax.text(0.35, 0.95, "a line is valid with ≥ 4 centroids and ≥ 60% of them within 0.08 m of it\n"
            "(RANSAC); its direction is used only after 0.05 m of travel. Valid lines feed\n"
            "the center line (steering) and the state machine (row end).",
            fontsize=8.2, va="top", linespacing=1.35)
    # (b) priority stack
    ax.text(6.9, 6.75, "(b) Who controls the wheels (top wins)", fontsize=10.5, fontweight="bold", va="top")
    layers = [
        ("PS4 joystick, L1 + left stick", "twist_mux priority 10: overrides the node at any moment", FILL_RED, RED),
        ("Pause topic", "/row_follower_v3/pause true → hold hands-free (e.g. for tape measurements)", FILL_RED, RED),
        ("Obstacle stop", "≥ 20 points in the box 0.3–1.5 m ahead, |y| ≤ 0.435 m for 3 scans → hold;\n"
         "10 clear scans → release", FILL_RED, RED),
        ("Sensor dropout", "no scans → nothing published → twist_mux stops in 0.5 s;\ngap > 1 s → detector "
         "reset and re-acquire", FILL_YEL, "#C9A227"),
        ("State machine", "ACQUIRE 0.05 m/s → FOLLOWING 0.20 m/s → CREEPING 0.05 m/s → ROW_END stop",
         FILL_BLUE, BLUE),
        ("Steering law", r"$\omega = \mathrm{clip}(-(k_1 x_t + k_2 h_e),\ \pm\omega_{max})$, halved each scan "
         "with no line", FILL_BLUE, BLUE),
    ]
    for i, (name, body, fc, ec) in enumerate(layers):
        y = 5.5 - i * 0.98
        box(ax, 6.9, y, 6.0, 0.85, fc=fc, ec=ec)
        ax.text(7.05, y + 0.62, name, fontsize=9.2, fontweight="bold", va="center")
        ax.text(7.05, y + 0.3, body, fontsize=7.9, va="center", linespacing=1.3, color="#333333")
    save(fig, "decision_logic.png")


if __name__ == "__main__":
    overview_beginner()
    lidar_basics()
    architecture_technical()
    scan_to_command()
    decision_logic()
