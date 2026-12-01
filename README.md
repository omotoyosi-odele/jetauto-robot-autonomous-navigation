# JetAuto Robotics: Motion Control to Autonomous Navigation

Two projects on a physical JetAuto robot with Mecanum wheels, using ROS 1:

1. **Motion control:** drive a precise 1-meter square, comparing open-loop (time-based) and closed-loop (odometry-based) control in Gazebo and on the real robot, where wheel slip breaks the simulation's assumptions.
2. **Autonomous navigation:** localize on a LiDAR map with AMCL and drive a multi-waypoint route with move_base, including obstacle avoidance.

## Part 1: Holonomic Motion Control

## Demo: Real Robot

https://github.com/user-attachments/assets/dee72d9c-f8a9-496a-aca4-2c83860a4cd7



## Movement Pattern
The robot executes the following sequence twice upon receiving user input:
1. **Move Forward:** 1 meter.
2. **Strafe Left:** 1 meter (without turning).
3. **Turn Clockwise:** 90 degrees in place.
4. **Strafe Right:** 1 meter.
5. **Advanced Holonomic Move:** Move Global South 1 meter while simultaneously rotating Counter-Clockwise 90 degrees to return to the exact starting position and orientation.

## Prerequisites
* ROS 1 (Melodic / Noetic)
* Python 2.7 or Python 3 (Scripts are written to be compatible with both)
* `jetauto_description` and `jetauto_controller` packages (for physical robot or Gazebo simulation)

## Setup

These are standalone ROS 1 (rospy) scripts. Run them on a machine with ROS Noetic or Melodic and the JetAuto packages installed: your computer for Gazebo, or the robot itself over SSH.

```bash
git clone https://github.com/omotoyosi-odele/jetauto-robot-autonomous-navigation.git
cd jetauto-robot-autonomous-navigation
source /opt/ros/noetic/setup.bash   # use melodic instead of noetic if that's your ROS version
```
## Scripts Included

### 1. `jetauto_closed_loop.py` (Best for Gazebo Simulation)

Uses Proportional (P) control and subscribes to the `/odom` topic to calculate exact positions and headings.

* **Why use this?** In Gazebo, odometry is mathematically perfect. This script continuously corrects its trajectory, resulting in a flawless 1-meter square.
* **Topics Used:** Subscribes to `/odom` (or `/jetauto_controller/odom`), Publishes to `/cmd_vel` (or `/jetauto_controller/cmd_vel`).

### 2. `jetauto_open_loop.py` (Best for Physical Robot)

A time-based kinematic controller. It calculates the necessary velocities ($v_x, v_y, \omega_z$) and runs them for a specific duration.

* **Why use this?** On the physical robot, Mecanum wheels slip against the floor. This slip causes internal wheel encoders (odometry) to drift, failing closed-loop scripts. This open-loop script includes **Calibration Dials** (multipliers) at the top of the code to manually tune the timing for real-world friction and battery voltage.

### 3. `jetauto_control.py` (Works for Both Gazebo & Physical Robot with a slight drift)

A standard time-based, open-loop kinematic controller. It calculates the base velocities ($v_x, v_y, \omega_z$) and publishes them for a strictly calculated duration, relying purely on mathematical formulas without any external sensor feedback or calibration multipliers.

* **Why use this?** It serves as the perfect foundational script to understand how ROS `Twist` commands and Mecanum wheel kinematics work in their purest mathematical form. While it provides a great universal baseline that runs on both simulated and real hardware, it acts "blind." Because it lacks sensor corrections and tuning dials, you will notice a slight drift in Gazebo (due to simulated physics engine micro-collisions) and a more significant drift on the physical robot (due to uncompensated floor friction and wheel slip).

## How to Run

### Running in Gazebo (Simulation)

1. Launch your Gazebo environment (make sure the simulation is **unpaused**):
```bash
roslaunch jetauto_gazebo jetauto_world.launch  # (Or your specific launch command)

```


2. In a new terminal, run the closed-loop script:
```bash
python3 jetauto_closed_loop.py

```


3. Press `Enter` when prompted in the terminal to begin the sequence.

### Running on the Physical Robot

1. SSH into the JetAuto robot and launch the base hardware controllers:
```bash
roslaunch jetauto_controller jetauto_controller.launch

```


2. In a new terminal, run the tuned open-loop script:
```bash
python3 jetauto_open_loop.py

```


3. *Note: If the robot falls short or turns too far, open `jetauto_open_loop.py` and adjust the `tune` variables at the top of the class, then run again.*

## Troubleshooting

* **Script says "Waiting for /odom data..." forever:**
* Check if your simulation is paused (simulated clock is frozen).
* Check if your topic names match. Run `rostopic list` to see if your robot uses `/odom` or `/jetauto_controller/odom`, and update the script accordingly.


* **Robot doesn't move but the script says it is running:**
* Verify the velocity publisher topic. Change `/cmd_vel` to `/jetauto_controller/cmd_vel` in the Python script to match the robot's hardware driver.


* **SyntaxError / TF Import Error:**
* Ensure the shebang at the top of the file is `#!/usr/bin/env python` and includes `# -*- coding: utf-8 -*-` to handle ROS's default Python 2 environment smoothly.


---

## Part 2: Autonomous Waypoint Navigation (Real Robot)

The second project moves from hand-tuned motion to autonomous navigation. The physical JetAuto localizes itself on a pre-built LiDAR map and drives through a sequence of waypoints using the ROS navigation stack (AMCL + move_base). Both recordings are RViz running on the robot, viewed over a remote connection.

### Demo: Four-Waypoint Route



https://github.com/user-attachments/assets/e84f06d9-d07c-4232-8d4e-f848c76f4934



### Demo: Automatic Localization, then Navigation with Obstacles



https://github.com/user-attachments/assets/954ca207-f230-4168-8fa1-ddbee79ba8c6



### How it works

* **Initial pose:** `waypoint_navigation_local.py` publishes a starting pose estimate, with position uncertainty, to AMCL on `/initialpose`.
* **Localization:** The robot rotates in place five times so its laser scans can be matched against the map and AMCL's particle cloud converges on its true pose.
* **Navigation:** Each waypoint (x, y, yaw) is sent to move_base. The global planner plans a route on the static map, and the local planner follows it while steering around obstacles in the local costmap.
* **Sequencing:** The script listens to `/move_base/result`. On success it waits two seconds and sends the next waypoint. If a goal is aborted, rejected or lost, it stops the sequence and logs a warning. Each goal is shown in RViz as a flag marker.

### Scripts

* `waypoint_navigation.py`: basic version. Assumes the robot has already been localized by hand in RViz (2D Pose Estimate) and sends the waypoints in order.
* `waypoint_navigation_local.py`: full version. Sets the initial pose, runs the localization rotations, then drives the four-waypoint route.

### Running it

With the JetAuto navigation stack (map, AMCL and move_base) running on the robot, and the robot's `jetauto_sdk` package available:

```bash
python3 waypoint_navigation_local.py
```

Press **Enter** once to start localization and again to start navigation. The waypoints and starting pose are set for this project's map. For a different map, change the `waypoints` list and the `set_initial_pose(...)` call, using RViz's **Publish Point** tool to read coordinates.

---

## Credits

Built for AIG240 (Robotics) at Seneca Polytechnic, Winter 2026. Code was written with AI assistance (Gemini for Part 1, Claude Opus for Part 2). I ran, debugged and tuned everything on the physical robot.
