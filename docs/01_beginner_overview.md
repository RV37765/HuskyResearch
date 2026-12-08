# 1. Beginner overview

This page explains what the robot does and how, without assuming robotics background. The technical
pages that follow give the exact details.

![The six steps](diagrams/overview_beginner.png)

## The job

A weeding robot has to travel along crop rows on its own before it can do anything about weeds. That means
three things:

1. **Drive between two rows** without touching the plants.
2. **Stay centered**, so the wheels keep clear of both rows.
3. **Know where the row ends**, and stop there instead of driving into the headland.

This project does all three with one sensor, a spinning laser scanner (LiDAR). No GPS, no camera, and no
map made in advance. The robot looks at the rows as they are on the day it drives.

![The platform and the test hallway](diagrams/platform.jpg)

The robot is a **Clearpath Husky A200**, a four-wheeled electric robot about the size of a large cooler. It
steers like a tank, by turning its left and right wheels at different speeds. On top sits a **Velodyne
VLP-16 LiDAR**, mounted upside down. So far the robot has been tested in a university hallway whose two
walls stand in for two crop rows.

## The key ideas, one at a time

**LiDAR: a lighthouse with a stopwatch.** The VLP-16 spins about 10 times per second. As it spins, 16
lasers stacked on top of each other fire short pulses of invisible light. Each pulse bounces off something
and comes back; the sensor times the round trip and turns it into a distance. One full turn gives about
29,000 distance readings, which together form a 3D "dot picture" of the surroundings called a **point
cloud**.

**Frames: whose left is it?** Because the sensor is mounted upside down, its own idea of "left" is the
robot's right. The first thing the software does is rotate every point into the robot's own frame of
reference (called `base_link`), so that left means the robot's left.

**Slicing: keep only what can be a row.** Most of the dots are floor, ceiling, or things behind the robot.
The software keeps only dots at plant height, a few metres ahead, and not too far to either side. In the
hallway that leaves mostly the two walls.

**k-means: sorting dots into two piles.** The remaining dots are sorted into a left pile and a right pile
with a standard method called k-means clustering. A trick makes it work for rows: distances along the
direction of travel count for only a quarter, so the dots are split by how far left or right they are,
not by how far ahead.

**Shape checks: is each pile really a row?** k-means always returns two piles, even if there is only one
row or none. So each pile must pass three checks: the two piles are far enough apart, each pile is thin
(rows are narrow lines, not blobs), and each pile stretches far enough forward. If only one pile passes,
the robot uses just that row.

**Centroid and memory.** Each accepted pile is reduced to a single point, its center (the **centroid**),
about 1.5 m ahead of the robot. One point does not show the direction of a row, so the robot remembers the
centroids from the last 1.5 seconds. It knows where it was when it saw each one because it tracks its own
movement from its wheels and a rotation sensor (**odometry**).

**RANSAC: voting for a straight line.** Through each row's remembered centroids, the software finds the
straight line that most of them agree with, ignoring stray points. This method is called RANSAC. A line is
trusted only if enough centroids agree with it.

**Steering: fix both position and angle.** From the two row lines, the software draws the center line
between them and measures two errors: how far the robot is from the center line (**cross-track error**) and
how much it is pointing away from the row direction (**heading error**). It then turns gently to reduce
both, the way a cyclist steers back to the middle of a lane while also straightening the handlebars.

**The state machine: the robot's traffic rules.** The robot is always in one of four states:

| State | What the robot does | When it changes |
|---|---|---|
| ACQUIRE | Creeps forward slowly, looking for rows | Both rows found → FOLLOWING |
| FOLLOWING | Drives at 0.2 m/s and steers | No row on either side → CREEPING |
| CREEPING | Slows down and keeps looking | A row comes back → keep going; nothing for 1.5 s → ROW_END |
| ROW_END | Stops | Stays stopped (turning into the next row is future work) |

A gap on **one** side (a missing plant, a doorway) is not a row end: the other row is still visible, so the
robot keeps following. Only when **both** rows disappear for 1.5 seconds does it stop.

**Safety layers.** Three things can always stop the robot: something in its path (the **obstacle stop**),
the laser data stopping (the robot then stops within half a second), and the operator, who can take over at
any moment with the PS4 controller.

**Drift correction: a compass that slowly turns.** The robot's rotation sensor reports a tiny false turn
(about 17° per minute) even when the robot is standing still. Left alone, that small error tilted the
robot's memory of the rows and pushed it 2.8 cm off center. The software now measures this false turn
whenever the robot is parked and subtracts it, which brought the robot back to 0.4 cm from center.

## How the work is checked

Every run on the robot is **recorded** (a "rosbag": all the sensor data and commands). The same code that
drives the robot can **replay** a recording on a laptop and produce a per-scan log, so any run can be
examined, measured and re-tested after a code change without driving again. Automated tests check each
piece of logic without any robot at all.

## Glossary

| Term | Meaning |
|---|---|
| LiDAR | Laser scanner that measures distances by timing light pulses |
| VLP-16 | The 16-laser LiDAR on this robot (Velodyne Puck) |
| Point cloud | The set of 3D points from one turn of the LiDAR |
| ROS | Robot Operating System: the software framework the robot runs (version Noetic) |
| Node | A running program in ROS |
| Topic | A named data stream between nodes, such as `/velodyne_points` or `/cmd_vel` |
| `base_link` | The robot's own coordinate frame: x forward, y left, z up |
| Odometry | The robot's estimate of its own movement, from wheels and a gyro |
| EKF | Extended Kalman filter: blends wheel and gyro data into one odometry estimate |
| k-means | A method that splits points into k groups (here, two rows) |
| Centroid | The average position of a group of points |
| RANSAC | A method that fits a line while ignoring outliers, by testing candidate lines |
| Cross-track error (x_t) | Sideways distance from the robot to the center line, positive to the left |
| Heading error (h_e) | Angle between the robot's heading and the row direction, positive to the left |
| State machine | Fixed rules for which mode the robot is in and when it switches |
| twist_mux | The robot's command switch: the joystick always outranks the autonomy |
| rosbag | A recording of ROS topics, replayable later |
| Report card | A one-screen summary of a replayed run |
| Hallway / field configuration | Two sets of detector settings: indoor walls vs real crop rows |
