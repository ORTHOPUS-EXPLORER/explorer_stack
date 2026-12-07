# Explorer command controllers

## Overview

ros2_control controllers for the joints of the Explorer arm from ORTHOPUS. The package provides one controller, `explorer_command_controllers/CustomController`, which can control each joint in effort, impedance, position or velocity mode.

It is used by `custom_controller_joint_control.launch.py` of `explorer_bringup`, with the configuration in `explorer_bringup/config/explorer_custom_controller.yaml`.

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

## Testing

Run the tests with: `colcon test --packages-select explorer_command_controllers`

## Documentation

The C++ API is documented in [explorer_custom_controller.hpp](include/explorer_command_controllers/explorer_custom_controller.hpp), and included in the stack's Doxygen documentation (see the stack README, "C++ documentation").
