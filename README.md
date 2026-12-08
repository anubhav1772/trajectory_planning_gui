<h1 align="center">Robotic Arm Trajectory Planning GUI</h1>

<p align="center">
  Motion planning, waypoint programming, and control
  of a 6-DoF robotic manipulator using C++, Qt, ROS, and MoveIt.
</p>

<p align="center">
  <img alt="C++" src="https://img.shields.io/badge/C%2B%2B-11-00599C?logo=cplusplus&amp;logoColor=white">
  <img alt="Qt5" src="https://img.shields.io/badge/GUI-Qt5-41CD52?logo=qt&amp;logoColor=white">
  <img alt="ROS" src="https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros&amp;logoColor=white">
  <img alt="MoveIt" src="https://img.shields.io/badge/Planning-MoveIt-467B66">
  <img alt="Gazebo" src="https://img.shields.io/badge/Simulation-Gazebo-E57823">
</p>

<p align="center">
  <a href="#demo">Demo</a> ·
  <a href="#features">Features</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="#installation">Installation</a>
</p>

## Overview

A desktop-based robotic manipulator control application
developed using C++ and Qt, with ROS and MoveIt as the
motion planning and execution backend.

The application provides an interactive environment for
joint-space and Cartesian-space motion planning, waypoint
programming, trajectory execution, manual jogging, and
real-time robot state visualization.

It integrates with a companion
[6-DoF robotic arm](https://github.com/anubhav1772/6-dof-robotic-arm)
simulated in Gazebo.

## Demo

### Cartesian Trajectory Planning

<p align="center">
  <img src="docs/media/cartesian_planning.gif"
       alt="Cartesian trajectory planning demonstration"
       width="90%">
</p>

<p align="center">
  Cartesian waypoint planning and trajectory execution
  using MoveIt and Gazebo.
</p>

[View original demonstration](https://drive.google.com/file/d/1UoxxS-7pokdOwdiFl92AJ5L-Jqb-CuxH/view)

## Features

| Module | Capabilities |
|---|---|
| Joint-space control | Joint targets, predefined poses, and waypoint sequences |
| Cartesian planning | End-effector pose targets and Cartesian waypoint planning |
| Robot kinematics | Forward and inverse kinematics |
| Trajectory processing | Iterative parabolic time parameterization |
| Teach mode | Robot pose recording and waypoint programming |
| Path visualization | Straight-line and planar arc previews with IK reachability markers |
| Manual jogging | Joint-space and Cartesian reference-frame jogging |
| Teleoperation | PS4 joystick integration |
| Visualization | Embedded RViz and camera feedback |
| Trajectory persistence | YAML-based waypoint storage and loading |
| Gripper control | Open, close, and intermediate position commands |

## Architecture

```mermaid
flowchart TD
    A[Qt Desktop Application] --> B[ROS Backend - QNode]

    B --> C[MoveIt]
    B --> D[ROS Action Clients]
    B --> E[Robot State Feedback]

    C --> F[Kinematics and Motion Planning]
    F --> G[Trajectory Time Parameterization]

    G --> H[ROS Controllers]
    D --> H

    H --> I[Gazebo - 6-DoF Robotic Arm]

    I --> E
    E --> J[Embedded RViz]
    J --> A
```

### Motion Planning Pipeline

1. Specify joint targets or Cartesian waypoints.
2. Generate a motion plan using MoveIt.
3. Apply trajectory time parameterization for Cartesian paths.
4. Execute the trajectory through ROS control interfaces.
5. Monitor robot state and execution feedback through the GUI.

Cartesian planning is executed asynchronously using
QtConcurrent to avoid blocking the user interface.

## Technology Stack

| Component | Technology |
|---|---|
| Programming language | C++11 |
| Graphical interface | Qt5 |
| Robotics middleware | ROS Noetic |
| Motion planning | MoveIt |
| Physics simulation | Gazebo 11 |
| Visualization | RViz |
| Linear algebra | Eigen |
| Configuration | YAML |
| Build system | CMake / Catkin |

## Installation

### Requirements

- Ubuntu 20.04
- ROS Noetic
- Gazebo 11
- MoveIt
- Qt5
- Eigen 3.4.0 (originally documented version)
- Boost
- yaml-cpp

Install the Qt and supporting dependencies:

```bash
sudo apt install qtbase5-dev qtcreator \
    libqt5multimedia5-plugins qtmultimedia5-dev \
    libyaml-cpp-dev libboost-all-dev libeigen3-dev \
    ros-noetic-moveit-visual-tools ros-noetic-joy
```

For the original Eigen source installation, refer to
[Eigen3 installation](Eigen3_installation).

### Clone and Build

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src

git clone https://github.com/anubhav1772/6-dof-robotic-arm.git
git clone https://github.com/anubhav1772/trajectory_planning_gui.git

cd ~/catkin_ws

source /opt/ros/noetic/setup.bash

rosdep install --from-paths src --ignore-src -r -y

catkin_make
source devel/setup.bash
```

Install the additional dependencies documented in the
companion robotic arm repository before building.

### Launch Simulation

Open separate terminals for Gazebo, MoveIt, and the GUI.
Source the workspace in each terminal.

**Terminal 1 — Gazebo**

```bash
roslaunch owr_gazebo owr_spawn.launch
```

**Terminal 2 — MoveIt and RViz**

```bash
roslaunch owr_moveit_config owr_simulation_execution.launch
```

**Terminal 3 — Trajectory Planning GUI**

```bash
roslaunch trajectory_planning_gui trajectory_planning_gui.launch
```

## Repository Structure

```text
trajectory_planning_gui/
├── config/        # Joystick configuration
├── include/       # C++ headers
├── launch/        # ROS launch files
├── msg/           # Custom ROS messages
├── resources/     # Qt resources and icons
├── src/           # GUI and motion planning backend
├── ui/            # Qt Designer interface
├── CMakeLists.txt
└── package.xml
```

## Scope and Compatibility

The project targets the original ROS Noetic and Ubuntu 20.04
environment. ROS 2 compatibility has not been established.

The application is configured for the companion 6-DoF
robotic arm. Adapting it to another manipulator requires
changes to the robot configuration and controller interfaces.

The documented execution workflow is simulation-based.
Hardware deployment requires additional safety checks and
validation.

## Related Project

- [6-DoF Robotic Arm — ROS and Gazebo](https://github.com/anubhav1772/6-dof-robotic-arm)

## License

See [LICENSE](LICENSE) for licensing information.
