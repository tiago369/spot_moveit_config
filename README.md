# Spot MoveIt Configuration

This repository contains the **MoveIt 2** configuration package for the Boston Dynamics Spot robot arm. It enables motion planning, collision checking, and kinematic control for both the 6-DOF arm and its gripper.

---

## Package Structure

The package is organized according to ROS 2 and MoveIt 2 standards:

* **`config/`**: Contains SRDF and YAML files defining robot groups, kinematics, and controller parameters.
* **`launch/`**: Python launch scripts to start the `move_group` node and RViz.
* **`package.xml`**: Defines dependencies such as `moveit_ros_move_group` and `spot_description`.

---

## Robot Configuration

The robot is split into two primary planning groups:

1. **arm**: Includes joints `arm_sh0`, `arm_sh1`, `arm_el0`, `arm_el1`, `arm_wr0`, and `arm_wr1`.
2. **gripper**: Controls the `arm_f1x` joint.

### Pre-defined Poses

Several semantic states are defined in `spot.srdf` for quick positioning:

* **Arm**: `stow` (folded position) and `ready` (standard operational pose).
* **Gripper**: `open` and `closed`.

---

## Technical Specifications

* **Kinematics**: Uses the `kdl_kinematics_plugin` for both the arm and gripper.
* **Planning**: Powered by **OMPL** (Open Motion Planning Library), primarily using the `RRTConnect` and `RRT` algorithms.
* **Controllers**: Configured for `FollowJointTrajectory` actions.
* **Safety**: Includes specific collision matrix (ACM) entries to disable self-collision checks between adjacent links and the robot body during stowage.

---

## Installation & Usage

### Prerequisites

* **ROS 2** (Humble or later recommended).
* **MoveIt 2**.
* **spot_description**: Ensure the Spot URDF package is in your workspace.

### Building

```bash
cd ~/ros2_ws
colcon build --packages-select spot_moveit_config
source install/setup.bash

```

### Launching

To launch the MoveIt environment (including `move_group` and RViz):

```bash
ros2 launch spot_moveit_config spot_moveit.launch.py

```
