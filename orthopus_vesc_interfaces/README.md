# orthopus_vesc_interfaces

## Overview

The `orthopus_vesc_interfaces` package provides custom ROS 2 interfaces for communicating with VESC motor controllers.

It defines messages and services to exchange controller configuration and state information, send commands, retrieve device-related information, and configure the operating mode of a joint.

## Interfaces

### Messages

#### Config.msg

Defines the configuration parameters associated with impedance control.

| Field | Type | Description |
|---|---|---|
| `timestamp` | `builtin_interfaces/Time` | Timestamp associated with the configuration. |
| `impedance_control_damping` | `float32` | Damping coefficient used by the impedance controller. |
| `impedance_control_stiffness` | `float32` | Stiffness coefficient used by the impedance controller. |

#### State.msg

Provides information about the current state of a joint and its associated VESC controller.

| Field | Type | Description |
|---|---|---|
| `timestamp` | `builtin_interfaces/Time` | Timestamp associated with the state information. |
| `joint_name` | `string` | Name of the joint associated with the controller. |
| `mode` | `string` | Current operating mode of the joint. |
| `state` | `string` | Current state of the controller. |
| `error` | `string` | Error information reported by the controller. |

### Services

#### Cmd.srv

Provides an interface for sending commands to the VESC controller and retrieving the corresponding response.

**Request**

| Field | Type | Description |
|---|---|---|
| `cmd` | `string` | Command to send to the controller. |
| `wait_for_ms` | `uint8` | Waiting time in milliseconds associated with command execution. |

**Response**

| Field | Type | Description |
|---|---|---|
| `ret` | `string` | Response returned by the controller. |

#### Dev.srv

Provides an interface to retrieve device-related information or help.

**Request**

No request parameters.

**Response**

| Field | Type | Description |
|---|---|---|
| `help` | `string` | Help information returned by the device. |

#### SetMode.srv

Provides an interface for configuring the operating mode of a specific joint.

**Request**

| Field | Type | Description |
|---|---|---|
| `joint_name` | `string` | Name of the joint whose operating mode must be changed. |
| `mode` | `string` | Operating mode to set. |

**Response**

| Field | Type | Description |
|---|---|---|
| `ret` | `bool` | Indicates whether the mode change was successful. |