# explorer_user_interfaces

## Description

The `explorer_user_interfaces` package provides a set of graphical user interfaces developed with **ROS 2 and rqt** to control and monitor the Explorer robot.

It includes three dedicated interfaces for Cartesian control, joint-by-joint control, and individual actuator control.

The interfaces are developed in Python and use Qt for their graphical layout.

## Graphical Interfaces

### 1. Arm Control

The `Arm Control` interface provides Cartesian control of the Explorer robot.

It offers the following features:

- **Cartesian control:** Control the robot's end-effector using Cartesian coordinates.
- **SpaceMouse configuration:** Select the operating mode of the SpaceMouse to adapt its behavior to the desired control scheme.
- **Joint position monitoring:** Display the current position of each Explorer joint.

**Screenshot:**

![Arm Control](images/arm_control.png)

### 2. Joint Control

The `Joint Control` interface allows the Explorer robot to be controlled joint by joint.

It provides direct control of each individual joint, allowing the operator to adjust the robot's configuration by commanding each joint independently.

**Screenshot:**

![Joint Control](images/joint_control.png)

### 3. Actuator Control

The `Actuator Control` interface provides individual control of a robot actuator.

Three control modes are available:

- **Velocity control:** Command the actuator using a target velocity.
- **Position control:** Command the actuator to reach a target position.
- **Torque control:** Command the actuator by applying a target torque.

**Screenshot:**

![Actuator Control](images/actuator_control.png)

## Usage

### Launching via rqt_gui

Run rqt:

```bash
ros2 run rqt_gui rqt_gui
```

Once rqt is running, load the desired interface from the menu:

**Plugins → Custom**

Three interfaces are available:

- **Arm Controller:** Cartesian control of the Explorer, SpaceMouse configuration and joint position monitoring.
- **Joint Controller:** Individual control of each Explorer joint.
- **Actuator Controller:** Individual actuator control in velocity, position or torque mode.

### Launch directly with ros2 run

You can directly launch a rqt GUI via the command:

```bash
ros2 run explorer_user_interfaces rqt_jointcontrol
```