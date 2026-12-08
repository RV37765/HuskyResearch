#!/bin/bash
# collect_robot_config.sh -- read-only snapshot of the Husky's own setup.
#
# Captures what is needed to understand or rebuild the robot if it is ever reimaged: OS and ROS
# versions, the Clearpath bringup in /etc/ros, the robot description (VLP-16 mount), the live ROS
# graph and parameters, the Velodyne / twist_mux / EKF settings, installed packages, network and
# LiDAR-link details, this repository's branch and commit, and the list of bags on the robot.
#
# It changes nothing on the robot, needs no sudo, and never stores passwords: password, psk,
# identity, token and key values are replaced by <redacted>, and credentials in git URLs too.
# Run it with the robot's normal bringup running (ROS sections are skipped if roscore is down):
#
#     bash ~/HuskyRealWork/tools/robot/collect_robot_config.sh
#
# It writes ~/robot_capture_<date>_<time>.tar.gz and prints the scp command to copy it off.

STAMP=$(date +%Y%m%d_%H%M)
OUT="$HOME/robot_capture_$STAMP"
mkdir -p "$OUT"
cd "$OUT" || exit 1

redact() {   # stdin -> stdout, secrets removed
  sed -E 's/((password|passwd|psk|passphrase|secret|token|identity|private[-_]?key)[^:=]*[:=][[:space:]]*).*/\1<redacted>/I' |
    sed -E 's#(https?://)[^/@[:space:]]+@#\1<redacted>@#g'
}
run() {      # run "file" "command..." : output (stdout+stderr) to file, redacted, never fails
  local f=$1; shift
  { echo "\$ $*"; timeout 20 bash -c "$*" 2>&1; echo; } | redact >> "$f"
}

echo "Collecting into $OUT ..."

# ---- system
run system.txt "date; hostname; uptime"
run system.txt "uname -a"
run system.txt "cat /etc/os-release"
run system.txt "lscpu | head -20"
run system.txt "free -h"
run system.txt "df -h ~ /"
run system.txt "python3 --version"

# ---- ROS environment and Clearpath bringup
[ -f /etc/ros/setup.bash ] && source /etc/ros/setup.bash >/dev/null 2>&1
run ros_env.txt "env | sort | grep -E '^(ROS|HUSKY|CPR|VELODYNE|CATKIN|CMAKE_PREFIX_PATH|PYTHONPATH)'"
if [ -d /etc/ros ]; then
  cp -rL /etc/ros etc_ros 2>/dev/null
  find etc_ros -type f -exec sh -c 'f="$1"; t=$(mktemp); sed -E "s/((password|passwd|psk|passphrase|secret|token|identity|private[-_]?key)[^:=]*[:=][[:space:]]*).*/\1<redacted>/I" "$f" > "$t" && mv "$t" "$f"' _ {} \;
fi
if [ -n "$HUSKY_URDF_EXTRAS" ] && [ -f "$HUSKY_URDF_EXTRAS" ]; then
  cp "$HUSKY_URDF_EXTRAS" urdf_extras.urdf
fi
run services.txt "systemctl list-units --type=service --all --no-pager | grep -i -E 'ros|husky|ds4|joy|velodyne|clearpath|upstart'"
for s in $(systemctl list-units --type=service --all --no-pager --plain 2>/dev/null | awk '{print $1}' | grep -i -E '^(ros|husky|ds4|velodyne)'); do
  run services.txt "systemctl cat --no-pager $s"
done

# ---- live ROS graph (only if a master is running)
if timeout 5 rostopic list >/dev/null 2>&1; then
  run ros_graph.txt "rosnode list"
  run ros_graph.txt "rostopic list -v"
  for n in $(rosnode list 2>/dev/null | grep -i -E 'twist_mux|ekf|velodyne|um7|joy|teleop|husky_node|controller'); do
    run ros_nodes.txt "rosnode info $n"
  done
  timeout 20 rosparam dump params_raw.yaml >/dev/null 2>&1 && redact < params_raw.yaml > params.yaml && rm -f params_raw.yaml
  timeout 10 rosparam get /robot_description > robot_description.urdf 2>/dev/null
  run ros_rates.txt "timeout 6 rostopic hz /velodyne_points"
  run ros_rates.txt "timeout 6 rostopic hz /odometry/filtered"
  run ros_rates.txt "timeout 6 rostopic hz /imu/data"
  run ros_tf.txt "timeout 6 rosrun tf tf_echo base_link velodyne"
  run ros_tf.txt "timeout 6 rostopic echo -n 1 /tf_static"
else
  echo "roscore not reachable: ROS graph sections skipped" > ros_graph.txt
fi

# ---- packages and workspace
run packages.txt "dpkg -l 'ros-noetic-*' | awk '/^ii/{print \$2, \$3}'"
run packages.txt "rospack list"
run packages.txt "pip3 list 2>/dev/null"
run workspace.txt "ls -la ~/catkin_ws/src"
run workspace.txt "cd ~/HuskyRealWork && git remote -v && git branch -vv && git log --oneline -10 && git status -sb && git stash list"

# ---- network and LiDAR link
run network.txt "ip -br addr"
run network.txt "ip -br link"
run network.txt "ip route"
run network.txt "bridge link show"
run network.txt "for f in stp_state forward_delay; do echo br0 \$f: \$(cat /sys/class/net/br0/bridge/\$f 2>/dev/null); done"
run network.txt "ethtool enp1s0"
run network.txt "ethtool --show-eee enp1s0"
for f in /etc/netplan/*.yaml; do
  [ -r "$f" ] && { echo "== $f"; redact < "$f"; } >> netplan_redacted.txt
done
[ -f netplan_redacted.txt ] || echo "netplan files not readable without sudo (skipped)" > netplan_redacted.txt
DIAG="$HOME/HuskyRealWork/src/husky_custom_sim/scripts/lidar_link_diag.sh"
[ -f "$DIAG" ] && run lidar_link.txt "bash $DIAG"

# ---- joystick and devices
run devices.txt "ls -l /dev/input/js* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null"
run devices.txt "ls -l /etc/udev/rules.d"
mkdir -p udev_rules && cp /etc/udev/rules.d/*.rules udev_rules/ 2>/dev/null

# ---- bags still on the robot
run bags_on_robot.txt "find ~ -xdev \\( -name '*.bag' -o -name '*.bag.active' \\) -printf '%TY-%Tm-%Td %TH:%TM  %10s  %p\n' 2>/dev/null | sort"
run bags_on_robot.txt "find ~ -xdev -name '*.bag' -printf '%s\n' 2>/dev/null | awk '{s+=\$1} END {printf \"total %.1f GB in %d bags\n\", s/1e9, NR}'"

# ---- final check and package
LEFT=$(grep -r -i -l -E '(password|psk)[^:=]*[:=][[:space:]]*[^<[:space:]]' . 2>/dev/null)
[ -n "$LEFT" ] && echo "CHECK these files by hand before sharing (possible secret left): $LEFT"
cd "$HOME" && tar czf "robot_capture_$STAMP.tar.gz" "robot_capture_$STAMP" && rm -rf "robot_capture_$STAMP"
echo
echo "Wrote $HOME/robot_capture_$STAMP.tar.gz ($(du -h "$HOME/robot_capture_$STAMP.tar.gz" | cut -f1))"
echo "Copy it to a laptop (PowerShell or a terminal on the laptop):"
echo "    scp $(whoami)@<robot-ip>:~/robot_capture_$STAMP.tar.gz ."
