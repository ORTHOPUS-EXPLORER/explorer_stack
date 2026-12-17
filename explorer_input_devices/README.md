# Explorer input devices

## Overview

Nodes turning the user's input devices into commands for the Explorer arm from ORTHOPUS: a 2-axis / 1-button joystick (e.g. Movis), the spacenav 3D mouse and an Xbox gamepad.

| Executable | Node name | Started by |
|---|---|---|
| `device_joystick` | `device_joystick` | `mode_0*.launch.py` of `explorer_user_interfaces_cpp` |
| `joystick_selector` | `joystick_selector` | `mode_0*.launch.py` of `explorer_user_interfaces_cpp` |
| `spacenav` | `device_spacenav` | `cartesian_control.launch.py` of `explorer_bringup` (`spacenav:=true`) |
| `xbox_gamepad_joint` | `joystick_input` | `joint_control.launch.py` of `explorer_bringup` |

The physical joystick and the web GUI's virtual joystick both publish a Cartesian velocity. `joystick_selector` forwards one of them to `command_node`, giving priority to the physical one.

## device_joystick

Turns a 2-axis / 1-button joystick (`sensor_msgs/Joy` from `joy_node`) into Cartesian velocity, gripper, speed and trajectory commands. What each axis does depends on the current mode, read from a mode file (see [Mode files](#mode-files)). A short or long click switches mode.

Cartesian controls are disabled until `command_node` reports the arm as `ready` (not retracted).

### Parameters

| Parameter | Description | Default |
|---|---|---|
| `mode_file` | Path of the mode file. Required: the node shuts down if it is missing or invalid. | `""` |
| `cartesian_command_topic` | Topic of the Cartesian velocity command. | `/explorer_user_interfaces/rqt_armcontrol/input_device_velocity` |
| `end_effector_pose_topic` | End effector pose, used by the complex, snake and joint_6 controls. | `/explorer_controllers/qp_solving/x_current` |
| `active_topic` | Topic telling whether the joystick is being handled. | `/explorer_input_devices/joystick/physical/active` |
| `sampling_period` | Period of the control loop (s). | `0.01` |
| `button_threshold_ms` | Press duration (ms) separating a short click from a long click. | `500` |
| `speed_change_threshold` | Stick deflection changing the speed level, for `change_speed`. | `0.95` |
| `activity_deadzone` | Stick deflection above which the joystick counts as handled. | `0.1` |

### Subscribed topics

* **`joy`** (`sensor_msgs/Joy`) Joystick axes and button.
* **`<end_effector_pose_topic>`** (`geometry_msgs/Pose`) Current end effector pose.
* **`/gripper/closure_direction`** (`std_msgs/String`) Stick direction closing the gripper: `avant`, `arriere`, `gauche` or `droite`. Remaps the `gripper` and `lock_gripper` axes.
* **`command_node/retract_status`** (`std_msgs/String`, latched) Arm state. Cartesian controls only work when `ready`.

### Published topics

* **`<cartesian_command_topic>`** (`geometry_msgs/TwistStamped`) Cartesian velocity, unscaled (`command_node` applies the speed level).
* **`/explorer_controllers/command_node/control_frame_selection`** (`explorer_msgs/ControlFrameSelection`) Frame of the Cartesian command (World, tool, drink).
* **`/command_node/gripper/velocity/commands`** (`std_msgs/Float64`) Gripper velocity. Only non-zero values and the stop are sent.
* **`command_node/trajectory/velocity/commands`** (`std_msgs/Float64`) Retract / deploy trajectory velocity. Only non-zero values and the stop are sent.
* **`command_node/mode_name`** (`std_msgs/String`) Current mode.
* **`<active_topic>`** (`std_msgs/Bool`) True while the stick is moved or the button pressed.
* **`/explorer_input_devices/joystick/gripper_lock`** (`std_msgs/Bool`) Gripper lock, toggled by two pushes of the `lock_gripper` axis within 2 s.

### Service clients

* **`command_node/set_speed_level`** (`explorer_msgs/SetSpeedLevel`) Shift the speed level by ±1, for `change_speed`.

## joystick_selector

Forwards the Cartesian command of either the physical or the virtual joystick to `command_node`. The physical joystick has priority while it moves or is handled, and for `physical_hold_seconds` after.

### Parameters

| Parameter | Description | Default |
|---|---|---|
| `physical_command_topic` | Command of the physical joystick. | `/explorer_input_devices/joystick/physical/velocity/commands` |
| `virtual_command_topic` | Command of the virtual joystick (web GUI). | `/explorer_input_devices/joystick/virtual/velocity/commands` |
| `selected_command_topic` | Topic the selected command is forwarded to. | `/command_node/robot/velocity/commands` |
| `physical_active_topic` | Activity of the physical joystick (`active_topic` of `device_joystick`). | `/explorer_input_devices/joystick/physical/active` |
| `input_timeout_seconds` | Time without command after which an input is ignored (s). | `0.5` |
| `activity_threshold` | Velocity above which an input counts as moving. | `1e-3` |
| `physical_hold_seconds` | Time the physical joystick keeps priority after it was last handled (s). | `0.2` |
| `watchdog_rate_hz` | Rate of the selection check (Hz). | `20.0` |

### Topics

* **`<physical_command_topic>`**, **`<virtual_command_topic>`** (`geometry_msgs/TwistStamped`, subscribed) Commands of both joysticks.
* **`<physical_active_topic>`** (`std_msgs/Bool`, subscribed) Physical joystick activity.
* **`<selected_command_topic>`** (`geometry_msgs/TwistStamped`, published) Selected command.

## spacenav (device_spacenav)

Turns the spacenav 3D mouse (`spacenav_node`) into a Cartesian velocity command. The command is each axis value squared (sign kept), for finer control near the center. The left / right buttons open / close the gripper.

### Parameters

| Parameter | Description | Default |
|---|---|---|
| `debounce_button_time` | Debounce time of the buttons (s). | `0.0` ([spacenav_settings.yaml](config/spacenav_settings.yaml)) |
| `static_trans_deadband` | Translation deadband of `spacenav_node`, used to rescale the axes. Must match `spacenav_node`. | `0.5` (launch file) |
| `static_rot_deadband` | Rotation deadband of `spacenav_node`, same use. | `0.5` (launch file) |
| `cartesian_command_topic` | Topic of the Cartesian velocity command. | `/explorer_user_interfaces/rqt_armcontrol/input_device_velocity` |

### Topics

* **`spacenav/joy`** (`sensor_msgs/Joy`, subscribed) 3D mouse axes and buttons.
* **`/explorer_user_interfaces/rqt_armcontrol/spacemouse_select`** (`std_msgs/Int64`, subscribed) Axes used: 0 all, 1 translation only, 2 rotation only, 3 translation and Z rotation.
* **`<cartesian_command_topic>`** (`geometry_msgs/TwistStamped`, published) Cartesian velocity.
* **`/command_node/gripper/velocity/commands`** (`std_msgs/Float64`, published) Gripper velocity.

## xbox_gamepad_joint (joystick_input)

Joint velocity control with an Xbox gamepad.

### Parameters

| Parameter | Description | Default |
|---|---|---|
| `debug` | Enable debug logs. Required (no default). | |

### Topics

* **`/joy`** (`sensor_msgs/Joy`, subscribed) Gamepad axes and buttons.
* **`/explorer_input_devices/xbox_gamepad_joint/dq_output`** (`std_msgs/Float64MultiArray`, published) 7 joint velocities: joints 1 to 6 then the gripper.

## Config files

All files are installed to `share/explorer_input_devices/config`.

Mode files (`device_joystick` and the web GUI, picked by the `mode_config_path` launch argument)

* **config_mode_0.yaml:** Default. Mode similar to Jaco's control mode.
* **config_mode_1.yaml**, **config_mode_1_1.yaml**, **config_mode_1_2.yaml**, **config_mode_1_3.yaml:** Variants with other mode sequences, adding the snake, gripper frame and gripper lock controls.

`joy_node` settings (picked by the `input_device` launch argument)

* **movis_joystick_settings.yaml:** Movis joystick, deadzone 0.7.
* **xbox_gamepad_settings.yaml:** Xbox gamepad, deadzone 0.05.

Spacenav

* **spacenav_settings.yaml:** `device_spacenav` parameters.

## Mode files

A mode file has a `mode_info` section (`name`, `display_name`, `description`) and a `button_mappings` section listing the modes. The first mode is active at startup.

```yaml
button_mappings:
  B1:                              # Mode name
    axes:
      - control_name: "complex_Y"  # What the axis does (see below)
        joystick_axis: "ax1"       # ax1 or ax2
        direction: 1               # 1 or -1 to invert
        scale: 3.0                 # > 0
        smoothing_alpha: 0.1       # Optional, 1.0 = no smoothing, 0.1 = heavy smoothing
        params:                    # Optional, depends on the control
          rotation_speed_scale: 0.04
    button:
      - long_click: "VITESSE"      # Mode switched to on a long click (empty for none)
      - short_click: "B2"          # Mode switched to on a short click (empty for none)
```

An inactive axis has an empty `control_name` and `joystick_axis`, with `direction` and `scale` at 0. Every axis accepts a `deadzone` param.

| `control_name` | Action |
|---|---|
| `cartesian_X`, `cartesian_Y`, `cartesian_Z` | Linear velocity, World frame. |
| `rotation_X`, `rotation_Y`, `rotation_Z` | Angular velocity, tool frame. |
| `gripper_X`, `gripper_Y`, `gripper_Z` | Linear velocity, tool frame. |
| `complex_X`, `complex_Y` | Horizontal linear velocity, the gripper also turning around the vertical axis as it moves around the base. Param: `rotation_speed_scale`. |
| `snake_X`, `snake_Y`, `snake_Z` | Linear velocity, the gripper turning toward the direction it moves in. Params: `max_coupling_gain`, `modulation_ratio`. |
| `joint_6` | Rotation of the wrist (joint 6). |
| `drink` | Rotation around the drink frame. |
| `gripper` | Open / close the gripper. |
| `lock_gripper` | Two pushes within 2 s lock / unlock the gripper. |
| `change_speed` | Pushing the stick past `speed_change_threshold` raises / lowers the speed level. |
| `trajectory_control` | Drives the retract / deploy trajectory. |

## Documentation

The C++ API is documented in the [headers](include/explorer_input_devices), and included in the stack's Doxygen documentation (see the stack README, "C++ documentation").
