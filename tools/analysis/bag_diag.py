"""Everything in a recorded run except the point clouds (first written for the 2026-11-03 fountain run).

Prints (times are seconds from the bag start):
  - joystick messages (should be none if L1 was never pressed)
  - every /rosout line from nodes other than the follower and the recorder
  - the gap in /velodyne_points, and the follower's / mux's last and first commands around it
  - yaw rate from three sources -- UM7 gyro, wheel odometry, EKF orientation -- in the
    parked-start, driving and parked-end windows, to show which source drifts and when

usage (ROS Noetic sourced): python3 bag_diag.py <bag>
Record /joy_teleop/cmd_vel, /husky_velocity_controller/cmd_vel, /rosout, /imu/data and
/husky_velocity_controller/odom with the run to get every section.
"""
import math
import sys

import rosbag


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main(path):
    bag = rosbag.Bag(path)
    t0 = bag.get_start_time()
    joy, logs, clouds, cmds, mux = [], [], [], [], []
    gyro, wheel, ekf = [], [], []
    for topic, msg, t in bag.read_messages():
        ts = t.to_sec() - t0
        if topic == "/joy_teleop/cmd_vel":
            joy.append((ts, msg.linear.x, msg.angular.z))
        elif topic == "/rosout":
            if "row_follower" not in msg.name and "record" not in msg.name:
                logs.append((ts, msg.name, msg.msg[:90]))
        elif topic == "/velodyne_points":
            clouds.append(ts)
        elif topic == "/cmd_vel":
            cmds.append((ts, msg.linear.x))
        elif topic == "/husky_velocity_controller/cmd_vel":
            mux.append((ts, msg.linear.x))
        elif topic == "/imu/data":
            gyro.append((ts, msg.angular_velocity.z))
        elif topic == "/husky_velocity_controller/odom":
            wheel.append((ts, msg.twist.twist.angular.z, msg.twist.twist.linear.x))
        elif topic == "/odometry/filtered":
            ekf.append((ts, yaw(msg.pose.pose.orientation), msg.twist.twist.linear.x))
    bag.close()

    print("JOYSTICK messages:", ["t=%.2f lin=%.2f ang=%.2f" % j for j in joy] or "none")

    gaps = [(a, b) for a, b in zip(clouds, clouds[1:]) if b - a > 0.3]
    for a, b in gaps:
        last_cmd = max((c for c in cmds if c[0] <= a + 0.2), default=None)
        next_cmd = min((c for c in cmds if c[0] > a + 0.2), default=None)
        last_mux = max((m for m in mux if m[0] <= a + 0.6), default=None)
        print("CLOUD GAP  %.2f -> %.2f s (%.1f s). follower last cmd %s, next %s; mux last %s"
              % (a, b, b - a, last_cmd, next_cmd, last_mux))

    print("ROSOUT (other nodes), first/last time per message:")
    seen = {}
    for ts, name, text in logs:
        key = (name, text)
        if key not in seen:
            seen[key] = [ts, ts, 0]
        seen[key][1] = ts
        seen[key][2] += 1
    for (name, text), (first, last, n) in sorted(seen.items(), key=lambda kv: kv[1][0]):
        print("  %3dx  %6.1f..%6.1f s  %s | %s" % (n, first, last, name, text))

    # Windows: parked before the robot first moves, driving, parked at the end.
    moving = [ts for ts, _, v in wheel if abs(v) > 0.05]
    start_move, end_move = moving[0], moving[-1]
    windows = [("parked start", 0.0, start_move - 0.5), ("driving", start_move + 1.0, end_move - 1.0),
               ("parked end", end_move + 2.0, 1e9)]
    print("YAW RATE (rad/s)  [robot first moves at %.1f s, last moves at %.1f s]" % (start_move, end_move))
    for name, a, b in windows:
        g = [z for ts, z in gyro if a <= ts <= b]
        w = [z for ts, z, _ in wheel if a <= ts <= b]
        e = [(ts, y) for ts, y, _ in ekf if a <= ts <= b]
        # EKF yaw rate: unwrapped yaw change over the window (cloud gap included; it is real time)
        if len(e) > 1:
            tot = 0.0
            for (_, y1), (_, y2) in zip(e, e[1:]):
                tot += math.atan2(math.sin(y2 - y1), math.cos(y2 - y1))
            ekf_rate = tot / (e[-1][0] - e[0][0])
        else:
            ekf_rate = float("nan")
        print("  %-13s %5.1f..%5.1f s | gyro %+.5f (n=%d) | wheel odom %+.5f (n=%d) | EKF %+.5f"
              % (name, a, min(b, ekf[-1][0]), sum(g) / max(len(g), 1), len(g), sum(w) / max(len(w), 1), len(w), ekf_rate))


if __name__ == "__main__":
    main(sys.argv[1])
