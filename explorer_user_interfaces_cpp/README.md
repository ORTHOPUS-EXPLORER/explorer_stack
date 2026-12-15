# Explorer user interfaces (C++)

## Overview

Middle layer node between the input devices and the controllers of the Explorer arm from ORTHOPUS. It scales the input device commands by the speed level, drives the deploy / retract trajectory, switches the ros2_control controllers accordingly, and shows the robot status on the LEDs.

| Executable | Node name | Started by |
|---|---|---|
| `command_node` | `command_node` | `command_node.launch.py` of `explorer_user_interfaces_cpp`, robot launch files of `explorer_bringup` |

## command_node

* **Speed level:** Cartesian commands are multiplied by `speed_level_multiplier * level` before being relayed. The level is set or shifted with the `set_speed_level` service, within [`min_speed_level`, `max_speed_level`].
* **Gripper:** the gripper velocity is integrated into a position in [0, 1] at 100 Hz and sent to the gripper controller. Nothing is sent while the velocity is 0.
* **Trajectory:** a non-zero trajectory velocity switches to the `joint_trajectory_controller` and moves the arm along the waypoints of `trajectory_file`: positive deploys (toward READY), negative retracts (toward RETRACTED), 0 holds. A Cartesian or gripper command switches back to the default controllers. Commands are held (zero velocity) while a switch is in progress.
* **LEDs:** until the arm is READY, the LEDs show its retract status, then the input device mode, with the commands of `led_status_file`. Published only when it changes.
* **Heartbeat:** `ready` is published at 10 Hz, true once the joint states are received and while no controller switch is in progress.

Velocity inputs (gripper, trajectory) not refreshed within 0.3 s fall back to 0, so a source that vanishes while moving doesn't keep driving the arm.

### Parameters

| Parameter | Description | Default |
|---|---|---|
| `default_controller_name_list` | Controllers active outside trajectory mode. Required: the node throws if empty. | `[]` |
| `active_trajectory` | Enable trajectory control. The node shuts down if `trajectory_file` can't be loaded. | `true` |
| `trajectory_file` | Path of the trajectory file. | `""` |
| `led_status_file` | Path of the LED status config. LEDs are not commanded when empty. | `""` |
| `use_qp_inria` | Use the INRIA QP controller. | `false` |
| `sampling_period` | Period of the control loop (s). | `0.01` |
| `min_speed_level` | Lowest speed level. | `1` |
| `max_speed_level` | Highest speed level. | `8` |
| `default_speed_level` | Speed level at startup. | `4` |
| `speed_level_multiplier` | Speed factor of one level. | `0.25` |
| `cartesian_velocity_output_topic` | Topic the scaled Cartesian command is relayed to. | `/explorer_user_interfaces/rqt_armcontrol/input_device_velocity` |

### Launch arguments

`command_node.launch.py` starts `command_node` with `joy_node` and `device_joystick`, for trying it without the full robot launch. It exposes:

* **`led_status_config`** LED status config file name, from `share/explorer_user_interfaces_cpp/config`. Default `led_status_mode_0.yaml`.

### Subscribed topics

* **`/joint_states`** (`sensor_msgs/JointState`) Joint positions.
* **`command_node/robot/velocity/commands`** (`geometry_msgs/TwistStamped`) Cartesian velocity, unscaled.
* **`command_node/gripper/velocity/commands`** (`std_msgs/Float64`) Gripper velocity: sign is open / close, magnitude is speed.
* **`command_node/trajectory/velocity/commands`** (`std_msgs/Float64`) Trajectory velocity: sign is deploy (+) / retract (-), magnitude is speed.
* **`command_node/mode_name`** (`std_msgs/String`) Input device mode, represented by the LEDs once READY.

### Published topics

* **`<cartesian_velocity_output_topic>`** (`geometry_msgs/TwistStamped`) Cartesian velocity, scaled by the speed level.
* **`/gripper_controller/commands`** (`std_msgs/Float64MultiArray`) Gripper position in range [0, 1].
* **`joint_trajectory_controller/joint_trajectory`** (`trajectory_msgs/JointTrajectory`) Trajectory toward the next waypoint.
* **`command_node/retract_status`** (`std_msgs/String`, latched) `retracted`, `in progress` or `ready`. Published when it changes.
* **`command_node/speed_level`** (`std_msgs/Int32`, latched) Speed level. Published when it changes.
* **`command_node/ready`** (`std_msgs/Bool`) Heartbeat.
* **`/command_node/reset_qp_solving`** (`std_msgs/Bool`) Resets `qp_solving` after a controller switch.
* **`/explorer_leds/command`** (`explorer_msgs/LedCommand`, latched) LED command of the robot status.

### Services

* **`command_node/set_speed_level`** (`explorer_msgs/SetSpeedLevel`) Set the speed level, or shift it.

### Service clients

* **`/controller_manager/switch_controller`**, **`/controller_manager/list_controllers`** (`controller_manager_msgs`) Controller switch. The node waits for them at startup.

## Config files

All files are installed to `share/explorer_user_interfaces_cpp/config`.

* **config_trajectory.yaml:** Deploy trajectory, from the retracted to the ready position.
* **led_status_mode_0.yaml**, **led_status_mode_1.yaml**, **led_status_mode_1_2.yaml**, **led_status_mode_1_3.yaml:** LED status configs, one per input device mode file.

## Testing

To launch unit tests, run:
```bash
colcon build --packages-select explorer_user_interfaces_cpp
colcon test --packages-select explorer_user_interfaces_cpp
colcon test-result --test-result-base build/explorer_user_interfaces_cpp --verbose
```

## Documentation

The C++ API is documented in the [headers](include/explorer_user_interfaces_cpp), and included in the stack's Doxygen documentation (see the stack README, "C++ documentation").
