## Overview

The `actuator_standalone` package provides a standalone interface to control a single actuator, both on **real hardware** and in **simulation**.

It supports three control modes:

- **Position control**
- **Velocity control**
- **Effort (torque) control**

The package is designed to test and operate an actuator independently, without requiring the full robot architecture. It relies on ROS 2 and `ros2_control` to provide a common control interface between real hardware and simulation.

### 1. Real Hardware

To operate an actuator on real hardware, three control modes are available.

#### Position Control

```bash
ros2 launch ros2_control_actuator real_actuator.launch.py
```

#### Velocity Control

```bash
ros2 launch ros2_control_actuator real_actuator_velocity.launch.py
```


#### Effort (Torque) Control

```bash
ros2 launch ros2_control_actuator real_actuator_effort.launch.py
```

#### Launch Arguments

The real hardware launch files support the following arguments:

| Argument | Description | Example |
|---|---|---|
| `can_id` | CAN ID of the target actuator. | `can_id:=1` |
| `can_port` | CAN interface used to communicate with the actuator. | `can_port:=can0` |

**Usage example:**

```bash
ros2 launch ros2_control_actuator real_actuator.launch.py can_id:=1 can_port:=can0
```

### 2. Simulation

To launch the actuator in simulation using Gazebo, run:

```bash
ros2 launch ros2_control_actuator simu_actuator.launch.py
```

The simulation relies on the actuator's URDF/Xacro description, Gazebo configuration and ros2_control interfaces.

The launch file initializes the simulated actuator and its associated controllers.```

## Actuator Control Interface

In both real hardware and simulation modes, the actuator can be controlled using two different interfaces:

- **RQT GUI:** Provides a graphical interface to send commands to the actuator.
- **Xbox Controller:** The actuator can also be controlled using the RB and LB triggers of an Xbox controller.

Both interfaces allow you to interact with the actuator without having to publish ROS 2 commands manually.

These control interfaces are available regardless of the selected operating mode (real hardware or simulation).