# Explorer command controllers

## Overview

ros2_control controllers for the joints of the Explorer arm from ORTHOPUS. The package provides two controllers:

* [`explorer_command_controllers/CustomController`](#customcontroller) controls each joint in effort, impedance, position or velocity mode.
* [`explorer_command_controllers/PositionSaturationController`](#positionsaturationcontroller) sits in front of `CustomController` and limits the distance between the position command and the measured position.

`CustomController` is used by `custom_controller_joint_control.launch.py` of `explorer_bringup`. `mode_0_impedance.launch.py` of `explorer_user_interfaces_cpp` uses both. Both are configured in `explorer_bringup/config/explorer_custom_controller.yaml`.

## CustomController

Chainable controller (`controller_interface::ChainableControllerInterface`), exported as plugin `explorer_command_controllers/CustomController` (see [explorer_command_plugin.xml](explorer_command_plugin.xml)).

### Parameters

Defined in [src/explorer_custom_controller_parameters.yaml](src/explorer_custom_controller_parameters.yaml) (`generate_parameter_library`).

| Parameter | Description | Default |
|---|---|---|
| `joints` | Joints to control (unique, not empty, read-only). | `[]` |
| `qp_interface_name` | Name of the exported reference interface of each joint. | `qp_position` |
| `simulation` | Simulation mode. Set automatically by the launch file from its `simulation` argument. | `false` |
| `debug` | Enable debug logs. | `false` |

Per joint, under `settings.<joint>`:

| Parameter | Description | Default |
|---|---|---|
| `mode` | Control mode: `effort`, `impedance`, `position` or `velocity`. | |
| `command_interface_names` | Command interfaces to claim. | `[]` |
| `state_interface_names` | State interfaces to claim. | `[]` |
| `impedance_damping` | Impedance damping, sent to the actuator. | |
| `impedance_stiffness` | Impedance stiffness, sent to the actuator. | |
| `enable_limits` | Apply the position limits below. | `true` |
| `position_command_min` | Minimum position command. | |
| `position_command_max` | Maximum position command. | |
| `position_step_max` | Maximum change of the position command per cycle. | |

### Subscribed topics

`std_msgs/Float64MultiArray`, one value per joint (alphabetical order). Messages with a NaN, or with fewer values than the joints supporting that command type, are dropped.

* **`~/effort/commands`** Effort commands.
* **`~/position/commands`** Position commands. Ignored in chained mode.
* **`~/velocity/commands`** Velocity commands.

### Exported reference interfaces

* **`<joint>/<qp_interface_name>`** Position reference of each joint, written by an upstream controller in chained mode (e.g. `qontrol_explorer`, see `explorer_custom_controller.yaml`).

### Services

* **`~/printJoints`** (`std_srvs/Empty`) Log each joint's interfaces and values, at debug level.

### Hardware interface

Used on activation:

* **`/explorer_<joint>/mode`** (`orthopus_vesc_interfaces/srv/SetMode`) Set the actuator mode, unless the joint is in position mode. Activation waits until this service is available.
* **`/explorer_<joint>/config`** (`orthopus_vesc_interfaces/msg/Config` topic) Send the impedance gains.

## PositionSaturationController

Chainable controller, exported as plugin `explorer_command_controllers/PositionSaturationController` (see [explorer_command_plugin.xml](explorer_command_plugin.xml)).

In impedance mode, the arm can be pushed away from its position command, by hand or by contact (environment). This controller limits that distance, and therefore how hard the arm pushes back.

```
qontrol_explorer or ~/position/commands --> PositionSaturationController --> CustomController
```

### Behavior

The command of each joint is kept within `threshold` of its measured position. `persistent` selects what happens when a joint pushed further than the threshold is released:

* **`false`**: it springs back to its original position.
* **`true`**: it springs back by about the threshold, then stays there.

Example with a 15° threshold and a joint pushed from 0° to 40° (friction and gravity ignored): it returns to 0° with `false`, and to 25° with `true`.

A joint pushed by less than the threshold always springs back completely.

### Parameters

Defined in [src/explorer_position_saturation_controller_parameters.yaml](src/explorer_position_saturation_controller_parameters.yaml) (`generate_parameter_library`).

Saturation, can be changed while running:

| Parameter | Description | Default |
|---|---|---|
| `position_error_saturation_enable` | Enable the saturation. | `true` |
| `position_error_saturation_threshold` | Maximum distance between command and measured position (rad), for all joints. | `0.2618` (15°) |
| `position_error_saturation_persistent` | Keep the new position after a push (see [Behavior](#behavior)). | `false` |

Interfaces, read-only:

| Parameter | Description | Default |
|---|---|---|
| `joints` | Joints to saturate (unique, not empty). | `[]` |
| `reference_interface_name` | Exported reference interface of each joint. | `qp_position` |
| `chained_controller_name` | Downstream controller. | `explorer_custom_controller` |
| `command_interface_name` | Downstream interface to write to, for each joint. | `qp_position` |
| `state_interface_name` | State interface used as measured position. | `position` |

### Tuning

The threshold limits the spring torque of each joint: `maximum torque = stiffness * threshold`.

* **Lower**: easier to move by hand, less spring back. Too low, the arm sinks under its own weight.
* **Higher**: the arm can push harder and hold more load.

> **Caution**
> * Release the arm and let it settle before changing these parameters, as it can move suddenly.
> * With `persistent: true`, `qontrol_explorer` does not know that the arm was moved: its direction of motion and joint limits become less accurate. Stay away from the joint limits.

### Subscribed topics

* **`~/position/commands`** (`std_msgs/Float64MultiArray`) Position commands (rad), one value per joint, in the order of `joints`. Ignored in chained mode. Invalid messages (NaN, infinite or missing values) are dropped.

### Exported reference interfaces

* **`<joint>/<reference_interface_name>`** Position reference of each joint, written by an upstream controller in chained mode (e.g. `qontrol_explorer`).

## Testing

Run the tests with: `colcon test --packages-select explorer_command_controllers`

## Documentation

The C++ API is documented in the headers, and included in the stack's Doxygen documentation (see the stack README, "C++ documentation"):

* [explorer_custom_controller.hpp](include/explorer_command_controllers/explorer_custom_controller.hpp)
* [explorer_position_saturation_controller.hpp](include/explorer_command_controllers/explorer_position_saturation_controller.hpp)
* [position_saturation.hpp](include/explorer_command_controllers/position_saturation.hpp): the saturation itself, independent of ROS
