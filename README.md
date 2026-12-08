# HuskyResearch: LiDAR-only row following on a Clearpath Husky A200

A Clearpath Husky A200 with an upside-down Velodyne VLP-16 drives between two crop rows, stays centered and
stops where the rows end, using the LiDAR alone: no map, no GNSS and no camera. It is the navigation base of
the VIPR AgRobotics weeding robot (University of Georgia). Fall 2026 built and validated the navigation; a
teammate is building the weeding arm separately.

![How the Husky drives itself down a row](docs/diagrams/overview_beginner.png)

## Status (December 2026)

| Capability | Status | Evidence |
|---|---|---|
| Row detection: k-means split, shape checks, RANSAC line per row | Working on the robot | Hallway runs, Oct-Nov 2026 |
| Steering to the center line | Working | 6.3 ± 2.6 cm RMS (detector estimate) over 7 logged runs |
| Row-end detection | Working | 13 of 13 row ends, stopped within 0.1 m of the end |
| Gaps on one side | Bridged | 1.9 m opening, stayed in FOLLOWING every run |
| Forward obstacle stop | Working | 6 of 6 stops, released about 1 s after the object left |
| LiDAR dropout handling | Working | Robot stops; following again 1.4 s after data returns |
| Gyro drift correction | Working, on by default | True offset from center 2.8 cm → 0.4 cm |
| Field (crop row) configuration | Drafted and tested offline | Holds 98% of scans at 15 cm of plant-like scatter |
| Turn into the next row, arm interface | Not part of the current system | ROW_END stops the robot |
| Tests in real crop rows | Not run yet | All hardware testing so far is indoors |

All hardware testing so far is indoors, in hallways whose walls stand in for crop rows. The full write-up is
the [Fall 2026 final report](docs/reports/Varghese_VIPR_Final_Report_Fall2026.pdf).

## Getting up to speed

Work through the package in this order. Each step says what to read or do, and how to tell you have it.

| Step | Read / do | You have it when |
|---|---|---|
| 1. The idea | [Beginner overview](docs/01_beginner_overview.md) and the diagram above | You can explain the six steps and the four states to someone else |
| 2. The code runs | [Quick start without the robot](#quick-start-without-the-robot-about-30-minutes) | Both test suites pass on your computer (40/40 and 32/32) |
| 3. Real data | Get the 2026-11-12 recordings (see the [data manifest](docs/11_data_manifest.md)), replay run B5 and read its report card | The report card shows ROW_END at about 5.5 m |
| 4. How it works | [From laser pulse to motion](docs/03_from_laser_to_motion.md) and [Decision logic](docs/04_decision_logic.md), with B5's replay CSV open | You can point to the scans where the state changes, and say why |
| 5. Where things are | [Technical architecture](docs/02_technical_architecture.md), [File map](docs/10_file_map.md) and [Configuration](docs/07_configuration.md); change one value with `replay_bag_log.py --override` | You can predict how a parameter change shows up in the report card |
| 6. What is proven | [Results](docs/08_results_and_status.md), [Known issues](docs/09_known_issues.md) and the [final report](docs/reports/Varghese_VIPR_Final_Report_Fall2026.pdf) | You know which results are indoor-only and which limits are open |
| 7. The robot | [Running the robot](docs/05_running_the_robot.md), first with an experienced operator | You have recorded, replayed and report-carded a hallway run |

Keep [Offline development](docs/06_offline_development.md) and the [analysis tools](tools/analysis/README.md) at
hand as references throughout.

## All guides

| # | Read | For |
|---|---|---|
| 1 | [Beginner overview](docs/01_beginner_overview.md) | Everyone: what the robot does, in plain words, with a glossary |
| 2 | [Technical architecture](docs/02_technical_architecture.md) | ROS graph, the node's modules, frames, the robot's software layout |
| 3 | [From laser pulse to motion](docs/03_from_laser_to_motion.md) | How the VLP-16 measures, and every processing step of one scan |
| 4 | [Decision logic](docs/04_decision_logic.md) | What counts as a row, the state machine, row ends, safety, drift correction |
| 5 | [Running the robot](docs/05_running_the_robot.md) | Access, safety, a lab session step by step, troubleshooting |
| 6 | [Offline development](docs/06_offline_development.md) | Setting up a computer, tests, bag replay, analysis tools, simulators |
| 7 | [Configuration reference](docs/07_configuration.md) | Every parameter, hallway vs field, how to tune |
| 8 | [Results and status](docs/08_results_and_status.md) | What has been measured, with the numbers |
| 9 | [Known issues](docs/09_known_issues.md) | Current limitations, what they look like, and how to work with them |
| 10 | [File map](docs/10_file_map.md) | Every folder and file: current, tool, or legacy |
| 11 | [Data manifest](docs/11_data_manifest.md) | Every recorded run (rosbag) and what it is good for |

## Quick start without the robot (about 30 minutes)

The detector, state machine and safety logic are plain Python + NumPy, so the tests run anywhere:

```bash
git clone https://github.com/RV37765/HuskyResearch.git      # or use the unzipped handoff folder
cd HuskyResearch/src/husky_custom_sim/scripts
python3 test_row_line_fit.py        # expect: 40/40 checks passed
python3 test_row_follower_v3.py     # expect: 32/32 checks passed
```

With ROS Noetic (Ubuntu 20.04, or WSL2 on Windows) and a recorded run, replay it through the identical code
and summarize it:

```bash
python3 replay_bag_log.py run.bag run.csv --drift-correct
python3 report_card.py run.csv
```

Details: [Offline development](docs/06_offline_development.md). Bags are not in git; see the
[data manifest](docs/11_data_manifest.md).

## Quick start on the robot

The robot's own bringup (LiDAR driver, odometry, joystick, velocity mux) starts at boot. Over SSH:

```bash
cd ~/HuskyRealWork && git pull
roslaunch husky_custom_sim row_follower_v3.launch            # env:=field for crop rows
```

**Safety: the node drives the robot as soon as it sees two rows.** Run it only with someone at the robot
holding the PS4 controller (hold L1 + left stick to take over) and the e-stop within reach. Read
[Running the robot](docs/05_running_the_robot.md) before the first session.

## Repository layout

```
src/husky_custom_sim/        ROS package: scripts (the pipeline, tools, tests), launch, config, maps, worlds
src/obstacle_avoidance/      Spring 2026 C++ obstacle-avoidance package (legacy)
tools/analysis/              Offline analysis and simulation tools (no robot needed)
tools/robot/                 Read-only capture of the robot's own configuration
docs/                        This documentation, diagrams and the final report
data/, results/, *.py (top)  Spring 2026 navigation trials and plots (legacy)
```

## People

- Faculty mentor: Dr. Md Sultan Mahmud, VIPR AgRobotics Program, University of Georgia
- Fall 2026 navigation (this work): Ryan Varghese
- Spring 2026 system: Ryan Varghese and Daniel Portillo
