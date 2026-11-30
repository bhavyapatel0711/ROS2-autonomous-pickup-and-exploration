# ROS2 Autonomous Pickup and Exploration

A simulated robot that explores an unfamiliar Gazebo world, builds a SLAM map, detects a small red cylinder with RGB-D vision, pauses Nav2, approaches and grasps the cylinder with inverse kinematics, then resumes exploration.

Completed as part of [WinteROS 2025](https://gymkhana.iitb.ac.in/instiapp/event/winteros-bootcamp--electronics-and-robotics-club-c538d1c6), a ROS bootcamp conducted by the Electronics and Robotics Club (ERC), IIT Bombay. Package and model provenance is documented in [Attribution](docs/ATTRIBUTION.md).

![Gazebo arm at the red cylinder during the successful pickup run](docs/evidence/cylinder-pickup.png)

The owner supplied this screenshot and confirmed the cylinder was lifted and that the robot covered the environment. Open the [compact Gazebo demo](docs/evidence/final-demo-preview.mp4) and select **View raw** to play or download it, or download the [original recording](docs/evidence/final-demo.mp4). The recording shows the cylinder being placed in Gazebo and the robot manipulating it; it is not a continuous record of the entire exploration path.

## What this repository contains

| Package | Purpose |
| --- | --- |
| `erc_ros2_navigation` | Integrated robot, Gazebo world, bridges, SLAM/Nav2 configuration and launch. |
| `erc_ros2_navigation_py` | Exploration/chase/pickup coordinator. |
| `explore_lite` | Frontier selection and navigation, adapted for the integrated state transitions. |
| `erc_gazebo_sensors_py` | RGB-D cylinder filter, chase controller and OpenCV preview. |
| `erc_ros2_simple_arm_py` | Arm IK and pickup trajectory. |
| `erc_trajectory_server` | Path visualization. |

The repository is a standalone ROS workspace. Packages shared with [SLAM Frontier Exploration ROS2](https://github.com/bhavyapatel0711/slam-frontier-exploration-ROS2) and [Robotic Arm Inverse Kinematics ROS2](https://github.com/bhavyapatel0711/robotic-arm-inverse-kinematics-ROS2) are copied here so this project can be cloned and built by itself. The cylinder position is not hardcoded; place `models/red_cylinder` manually at a reachable location in Gazebo.

## Requirements and build

Use Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install_ubuntu/), and a desktop or VNC display.

```bash
bash scripts/bootstrap_ubuntu.sh
source scripts/env.sh
```

The setup script installs ROS–Gazebo integration, Nav2, SLAM, controllers and OpenCV dependencies, resolves package dependencies with `rosdep`, and runs `colcon build --symlink-install`. Source `scripts/env.sh` in every new shell. The source and referenced Gazebo models are in this repository; the old Docker image and VNC configuration are not.

## Run

Terminal 1 — Gazebo and robot:

```bash
source scripts/env.sh
ros2 launch erc_ros2_navigation spawn_robot.launch.py rviz:=false
```

Wait until Gazebo shows the robot. Use Gazebo's Resource Spawner to place `models/red_cylinder` at a reachable location away from the robot's starting pose.

Terminal 2 — SLAM, Nav2, exploration, vision, pickup, RViz and OpenCV:

```bash
source scripts/env.sh
ros2 launch erc_ros2_navigation autonomous_pickup.launch.py
```

Keep both terminals open. Stop Terminal 2 first, then Terminal 1, with Ctrl+C. This launch already includes SLAM and Nav2; do not start duplicate navigation nodes. `ROS_DOMAIN_ID=77` is set by `scripts/env.sh` unless you override it.

## How it works

1. SLAM Toolbox builds `/map` from LiDAR and TF.
2. `explore_lite` finds map frontiers and sends reachable free-space goals to Nav2.
3. OpenCV combines HSV red color with RGB-D physical-size checks, rejecting the larger red fire hydrant.
4. The coordinator cancels Nav2 and waits for exploration to pause before enabling the chase controller.
5. The chase controller aligns the robot; the pickup node estimates a 3D target and uses IK to close and lift the gripper.
6. The coordinator resumes exploration after the pickup attempt.

The three-panel OpenCV window shows the **raw** HSV mask even for red objects that are rejected. A green target outline indicates a contour that passed the cylinder checks.

## Evidence and attribution

- [Pickup screenshot](docs/evidence/cylinder-pickup.png).
- [Compact Gazebo demo](docs/evidence/final-demo-preview.mp4) (about 2 minutes 13 seconds, 1.5 MB) and [original recording](docs/evidence/final-demo.mp4) (35 MB).
- [Evidence notes](docs/evidence/README.md).
- [Upstream credit and model note](docs/ATTRIBUTION.md).

