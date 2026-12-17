# Orthopus VESC Interface

## Overview

ros2_control hardware interface for the Orthopus actuators of the Explorer arm from ORTHOPUS: VESC-based motor boards driven over CAN. Each instance drives one board, that is one motor joint and, optionally, the auxiliary servo wired to the same board (the gripper on joint 6).

| Plugin | Type | Used by |
|---|---|---|
| `orthopus_vesc_interface/VESCInterface` | `hardware_interface::ActuatorInterface` | [explorer_actuators.ros2_control.xacro](../explorer_description/ros2_control/explorer_actuators.ros2_control.xacro) of `explorer_description` (one instance per joint), [actuator.ros2_control.xacro](../actuator_standalone/description/ros2_control/actuator.ros2_control.xacro) of `actuator_standalone` |

The CAN protocol is implemented in the `orthopus_vesc` library ([libs/orthopus_vesc](../libs/orthopus_vesc)), and the messages and services are in [orthopus_vesc_interfaces](../orthopus_vesc_interfaces). `explorer_command_controllers` sets the joint modes and impedance gains through this interface, and the web GUI (`explorer_user_interfaces_web`) shows the joint states it publishes.

## VESCInterface

The CAN traffic doesn't happen in `read()` and `write()`. A single `orthopus::VESCHost` per process does it in its own threads: it streams the references to every board at fixed rates, and writes the received measures into the state interfaces. Command and state interfaces point straight at the values these threads use.

* All instances share the same `VESCHost`, and so the same CAN port. The first instance to start creates it, with its own `host_id` and stream rates.
* URDF joints are mapped to the board joints by order: the first joint of the `<ros2_control>` block is the motor, the second one the auxiliary servo.
* A board only moves when its joint has a control mode (other than `off`) and its stream enabled. Both are set by `default_mode` on activation, or by the `mode` service.

| Lifecycle step | Action |
|---|---|
| Init | Reads the parameters, creates the `VESCHost` and scans the CAN bus if not done yet, and waits for the board. Fails if the board doesn't answer, or doesn't have a joint or interface listed in the URDF. |
| Configure | Creates the services and topics below, and publishes the current joint state. |
| Activate | On real CAN, waits up to 1 s for a fresh measure, resets the references to 0 and the position reference to the measured position (so the joint doesn't jump). Then applies `default_mode`. |
| Deactivate | Sets every joint to `off` and stops its stream: velocity and effort references go to 0, the position reference holds the last measured position. |

At every control cycle:

* **`read()`** Logs a warning (throttled) when no measure was received for 200 ms, and fails after 400 ms: CAN feedback is then considered frozen.
* **`write()`** Feeds the command watchdog of each joint. If `write()` stops being called for 200 ms, the `VESCHost` sends a stationary command instead of the last references. Fails when a joint reached `can_write_fail_threshold` consecutive CAN write failures.

Claiming a command interface (controller switch) only marks it in use: it doesn't change the control mode of the board.

### Parameters

Hardware parameters, set with `<param>` in the `<hardware>` tag of the `<ros2_control>` block.

| Parameter | Description | Default |
|---|---|---|
| `can_port` | CAN interface. A name starting with `v` (e.g. `vcan0`, `vxcan1`) selects virtual CAN: simulated board responses, no firmware check, no wait for a measure on activation. | Required |
| `can_id` | CAN id of the board. | Required |
| `default_mode` | Control mode applied on activation (see [Modes](#modes)). | `off` |
| `can_write_fail_threshold` | Consecutive CAN write failures after which `write()` fails. | `5` |
| `debug` | `true` sets the `VESCInterface` logger to DEBUG. | `false` |

`VESCHost` parameters, required only by the instance that creates the `VESCHost` (ignored by the others):

| Parameter | Description | Default |
|---|---|---|
| `host_id` | CAN id of the host. | Required |
| `rt_stream_rate` | Rate the references are streamed at (Hz). | Required (`250` in [explorer.urdf.xacro](../explorer_description/urdf/explorer.urdf.xacro)) |
| `aux_servo_stream_rate` | Rate the auxiliary servo reference is streamed at (Hz). | Required (`50` in explorer.urdf.xacro) |
| `aux_config_stream_rate` | Rate the impedance gains are streamed at (Hz). | Required (`10` in explorer.urdf.xacro) |

### Interfaces

The URDF can only list interfaces the board has. Every command interface of the board is exported, even the ones the URDF doesn't list.

| Joint | Command interfaces | State interfaces |
|---|---|---|
| Motor | `position`, `velocity`, `effort`, `mode` | `position`, `velocity`, `acceleration`, `effort` |
| Auxiliary servo | `position` | `position` |

### Services

Named after the hardware component, e.g. `/explorer_joint_1/mode`.

* **`~/mode`** (`orthopus_vesc_interfaces/SetMode`) Sets the control mode of a joint (see [Modes](#modes)) and enables its stream. `ret` is `false` if the joint doesn't exist, and also if the joint already is in that mode.
* **`~/command`** (`orthopus_vesc_interfaces/Cmd`) Sends `cmd` to the board terminal, and returns what the board printed within `wait_for_ms` (at most 255 ms).
* **`~/dev`** (`orthopus_vesc_interfaces/Dev`) Debug placeholder: logs the `VESCHost` address.

### Subscribed topics

* **`~/config`** (`orthopus_vesc_interfaces/Config`) Damping and stiffness of the impedance mode, sent to the board on the config stream.

### Published topics

* **`~/state`** (`orthopus_vesc_interfaces/State`, latched) State, error and mode of the board, as text. Published when the board status changes.

```bash
# Put joint_1 in position mode
ros2 service call /explorer_joint_1/mode orthopus_vesc_interfaces/srv/SetMode "{joint_name: joint_1, mode: position}"

# Watch the board state
ros2 topic echo --qos-durability transient_local /explorer_joint_1/state
```

### Modes

| Mode | Board control |
|---|---|
| `off` | No control. Any unknown mode name is also `off`. |
| `position` | Position. |
| `velocity` | Velocity. |
| `effort` | Torque. |
| `impedance` | Impedance, with the gains from `~/config`. |
| `custom` | Custom firmware mode. |

## Documentation

The C++ API is documented in the [headers](include/orthopus_vesc_interface), and included in the stack's Doxygen documentation (see the stack README, "C++ documentation").
