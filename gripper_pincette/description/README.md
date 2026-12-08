 Gripper Pincette

## Overview

The `gripper_pincette` package provides the description and simulation of the Pincette gripper for ROS 2.

It includes the URDF/Xacro model, visual and collision meshes, Gazebo configuration and ROS 2 Control integration.

## Usage

### View the URDF

To visualize the gripper in RViz, launch:

```bash
ros2 launch gripper_pincette view_gripper.launch.py
```

The joint_state_publisher_gui allows you to manually change the position of each joint.

### Launch the Simulation

To launch the gripper simulation in Gazebo, open a terminal and run:

```bash
ros2 launch gripper_pincette gripper_pincette.launch.py
```

You can run the simulation with the following argument:

- gui:=true to activate RViz.