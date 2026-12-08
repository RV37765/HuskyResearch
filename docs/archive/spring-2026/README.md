# Spring 2026 notes (archived)

These four documents describe the Spring 2026 system: slam_toolbox mapping and localization, move_base
navigation, and the first sessions on the real robot. They are kept for history. The current system
(Fall 2026, LiDAR-only row following with no map) is documented in [the main README](../../../README.md).

Read them with these corrections in mind:

- The Husky's onboard computer is a standard **x86-64 PC** running Ubuntu 20.04 and ROS Noetic.
  It is not an NVIDIA Jetson, although some of these notes assume one.
- The robot's copy of this repository lives in `~/HuskyRealWork`, with the `husky_custom_sim` package
  symlinked into `~/catkin_ws/src` (see `docs/05_running_the_robot.md`).
- Robot credentials are not stored in the repository. Ask the lab.
- The SLAM, move_base and `row_follower.py` / `row_follower_v2.py` workflows described here are not used
  by the current pipeline (`row_follower_v3.launch`).

| File | What it covered |
|---|---|
| `overview_3.13.md` | Project overview as of March 13, 2026 |
| `partner_onboarding.md` | Onboarding notes for the Spring teammate |
| `real_robot_setup.md` | First real-robot sessions: discovery commands, network, SLAM bring-up |
| `running_info.md` | Command reference for the Spring simulation and SLAM workflows |
