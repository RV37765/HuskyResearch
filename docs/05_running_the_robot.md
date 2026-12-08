# 5. Running the robot

## 5.1 Safety rules (read first)

- `row_follower_v3` **drives the robot** as soon as it sees rows. Start it only when someone is at the robot
  with the **PS4 controller in hand** (hold **L1 + left stick** to take over; releasing L1 hands control back)
  and the **e-stop** within reach.
- Clear the path ahead and stand behind the robot. A person within about 2 m beside it looks like a row.
- Start the recorder first, get L1 in hand, then start the node. Stop the node before the recorder.
- Reading topics, logs and copying files over SSH is always safe; anything that publishes `/cmd_vel`
  (`row_follower_v3`, the Spring `move_base` / `navigate.py` workflows) is not.

## 5.2 Getting onto the robot

| | |
|---|---|
| Hostname / user | `cpr-a200-1051` / `administrator` (password from the lab; it is not stored in this repository) |
| Ethernet | Plug a cable into the robot; it is always `192.168.131.1`. If your laptop gets no address, give its Ethernet adapter a static `192.168.131.x/24` (not .1, and not .20, which is the LiDAR). |
| WiFi | Campus WiFi with a changing address. Over Ethernet run `hostname -I`: the second address is the WiFi one, usable from anywhere on the campus network for the rest of the session. |
| Windows tip | WSL2 cannot reach the robot's subnet. Use PowerShell or Windows Terminal for `ssh` and `scp`. |

```bash
ssh administrator@192.168.131.1          # or the WiFi address
```

The robot's bringup (base, LiDAR driver, EKF, joystick, twist_mux) is already running after power-on.
Check it in a few seconds:

```bash
rostopic hz /velodyne_points             # ~9.9 Hz
rostopic hz /odometry/filtered           # a steady rate
ls /dev/input/js*                        # PS4 controller present (js0)
```

## 5.3 Start of every session

```bash
cd ~/HuskyRealWork && git status -sb && git pull && git log --oneline -1
cd src/husky_custom_sim/scripts
python3 test_row_line_fit.py | tail -1        # 40/40
python3 test_row_follower_v3.py | tail -1     # 32/32
bash lidar_link_diag.sh                       # when the next LiDAR link drop is due (see 5.7)
df -h ~                                       # room for bags (~0.2-1 GB per run)
```

First session after the handoff: the robot's clone was on a development branch. Switch it to `main` once:

```bash
cd ~/HuskyRealWork && git fetch origin && git checkout main && git pull
```

## 5.4 A run

Open three or four SSH terminals.

```bash
# T1: record (start first)
mkdir -p ~/bags/$(date +%m%d) && cd ~/bags/$(date +%m%d)
rosbag record --lz4 -o run /velodyne_points /odometry/filtered /cmd_vel /tf_static \
    /joy_teleop/cmd_vel /husky_velocity_controller/cmd_vel /husky_velocity_controller/odom \
    /imu/data /row_follower_v3/pause /rosout

# T2: drive (L1 in hand first)
roslaunch husky_custom_sim row_follower_v3.launch                  # hallway defaults
roslaunch husky_custom_sim row_follower_v3.launch env:=field       # crop rows

# T3 / T4: hands-free hold and resume, e.g. for tape-measure readings (pre-type, press Enter when needed)
rostopic pub -1 /row_follower_v3/pause std_msgs/Bool "data: true"
rostopic pub -1 /row_follower_v3/pause std_msgs/Bool "data: false"
```

`-o run` gives time-stamped names (`run_2026-12-01-13-28-49.bag`), so nothing is overwritten. Keep
`/tf_static` in every recording: the replay needs it to rebuild the sensor transform.

What you will see in T2: a parameter summary, then the robot holds still for up to 4 s while it learns the
gyro bias, creeps in ACQUIRE, and switches to FOLLOWING once both rows are found (5.5–6.7 s after start with
solid rows on both sides). At the row end it logs `CREEPING`, then `ROW_END reached -- stopped`. Stop T2 with
Ctrl-C, then T1.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `env` | `hallway` | Configuration overlay: `hallway` or `field` |
| `k_lateral`, `k_heading`, `max_angular` | 0.3, 0.3, 0.08 | Steering gains and turn-rate cap (rad/s) |
| `obstacle_stop` | `true` | Forward obstacle stop |
| `drift_correct` | `true` | Gyro drift correction (set `false` only for A/B comparisons) |
| `stall_reset_sec` | 1.0 | Detector reset after a gap in scans |
| `row_half_width`, `roi_y_abs_max`, `z_min`, `z_max` | from the overlay | Per-run overrides for a new site |

Example for a surrogate outdoor row of trash cans 1.6 m apart:
`roslaunch husky_custom_sim row_follower_v3.launch env:=field row_half_width:=0.8 roi_y_abs_max:=1.4 z_min:=0.20`.

## 5.5 After every run (on the robot, before the next one)

```bash
cd ~/HuskyRealWork/src/husky_custom_sim/scripts
python3 replay_bag_log.py ~/bags/<MMDD>/<run>.bag ~/bags/<MMDD>/<run>.csv --drift-correct
python3 report_card.py ~/bags/<MMDD>/<run>.csv
```

- Pass the same settings the run used: `--env field`, `--k-lateral/--k-heading/--max-angular`, and
  `--drift-correct` whenever the run had drift correction on (the default since November 2026; the replay's
  own default is off).
- The report card prints RUN, STATES, DETECTION, OPENINGS, TRACKING, STEP, STEERING, OBSTACLE, PAUSES and
  ODOMETRY sections. Its centering numbers are the **detector's belief**; real accuracy needs tape
  measurements, which the PAUSES section lines up with each hands-free stop.
- Running the replay on the robot avoids copying a large bag over slow WiFi before deciding the next run.

## 5.6 Copying bags off the robot

From PowerShell on the laptop (later, or over Ethernet, which is much faster than WiFi):

```powershell
scp administrator@<robot-ip>:~/bags/<MMDD>/<run>.bag C:\path\to\HuskyBags\<date>\
```

Bags never go into git. Record what each one is in the [data manifest](11_data_manifest.md).

## 5.7 Known robot behaviors

| Behavior | What to do |
|---|---|
| **LiDAR link drops**: the LiDAR's Ethernet link drops in bursts of three about every 13.7 min after power-up (818–824 s apart), costing ~39 s of scans, parked or driving | `bash lidar_link_diag.sh` prints when the next burst is due; start runs right after one for ~12 clean minutes. The robot stops by itself during a drop and resumes 1.4 s after scans return. |
| Robot holds still for a few seconds at start | Normal: learning the gyro bias (up to 4 s). |
| Stays in ACQUIRE | Needs both rows; start beside solid rows or walls on both sides. |
| Stops mid-row with `OBSTACLE in path` | Something is in the box 0.3–1.5 m ahead; it releases ~1 s after the path clears. |
| Stops where both sides open at once | Known limitation (coincident gaps); see [Known issues](09_known_issues_and_next_steps.md). |
| Does not move after ROW_END | ROW_END is terminal; restart the node. |
| Brief stops while driving | An accidental L1 touch overrides the node; check `/joy_teleop/cmd_vel` in the bag. |

## 5.8 Measuring a new site

With the robot parked between two walls or rows (bringup running, no follower), measure the geometry the
sensor actually sees. It never publishes `/cmd_vel`:

```bash
rosrun husky_custom_sim measure_corridor.py            # spacing, half-width, offset, suggested roi_y_abs_max
```

Use its row spacing for `row_half_width` (half of it) and its suggestion for `roi_y_abs_max`.

## 5.9 Troubleshooting

| Symptom | Likely cause | Check |
|---|---|---|
| `waiting for first /odometry/filtered message` | EKF not running | `rostopic hz /odometry/filtered`; reboot the robot if bringup failed |
| Node starts but never drives, no transform logged | `/tf_static` missing the `velodyne` frame | `rosrun tf tf_echo base_link velodyne` |
| No `/velodyne_points` | LiDAR link drop or the sensor powered down | `bash lidar_link_diag.sh`; look at whether the sensor spins |
| Joystick does nothing | Controller not paired / `ds4drv` | `ls /dev/input/js*`; re-pair the PS4 controller |
| Robot weaves | Gains, or a one-sided estimate in a section with openings | Report card TRACKING / STEERING; try the field gain rule in [Configuration](07_configuration.md) |
| Replay disagrees with the live run | Replay settings differ from the run (env, gains, drift flag) | Report card / CSV `replay_angular` vs `cmd_angular` |
