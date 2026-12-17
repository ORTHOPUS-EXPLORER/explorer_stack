# Explorer bringup

## Overview

Launch file package for booting up Explorer arm from ORTHOPUS.

## Testing

Run the launch integration tests with: `colcon test --packages-select explorer_bringup`

## Config files

All files are installed to `share/explorer_bringup/config` and loaded by the launch files below.

ros2_control controller configurations (loaded by `controller_manager`)

* **explorer_controller.yaml:** Default controller config, used by `cartesian_control` and `joint_control`. Controller manager at 250 Hz with `joint_state_broadcaster`, `forward_position_controller` (from `joint_1` to `joint_6`), `gripper_controller` (for `right_finger_joint`), `joint_trajectory_controller` (started inactive) and `qontrol_explorer` (Qontrol velocity controller, used when `use_qp_inria:=true`).
* **explorer_custom_controller.yaml:** Controller config for `custom_controller_joint_control`. Controller manager at 500 Hz with `explorer_custom_controller` (`explorer_command_controllers/CustomController`: per-joint mode, command/state interfaces, impedance stiffness and damping, position limits and maximum step), plus `qontrol_explorer` chained on it, `joint_trajectory_controller` and `gripper_controller`.

Cartesian QP solver settings (`qp_solving` node of `explorer_controllers`, started by `cartesian_control` when `use_qp_inria:=false`)

* **settings_POC2.yaml:** Parameters for the POC2 arm (by default, `use_POC2:=true`). QP weights (Cartesian velocity, joint velocity, Cartesian pose, joint centering), movement detection and adaptive snap thresholds, joint limits, SRDF group and end effector names, control frames and maximum joint velocity.
* **[LEGACY] settings_POC1.yaml:** Same parameters for the POC1 arm (`use_POC2:=false`). 

Joint control settings (`joint_output_integrator` node of `explorer_controllers`)

* **settings_joint_POC2.yaml:** Joint limits of the POC2 arm, used by `joint_control` and `custom_controller_joint_control`.
* **[LEGACY] settings_joint_POC1.yaml:** Joint limits of the POC1 arm. Not loaded by any launch file at the moment.

Simulation

* **bridge.yaml:** `ros_gz_bridge` topic mapping between Gazebo and ROS 2 (`clock`, `joint_states`, `odom`, `tf`, `cmd_vel`, `imu`, `scan`, `camera/camera_info`), used when `simulation:=true`.

## Launch files

Except for `standalone_camera`, the launch files start either the real robot or a Gazebo simulation, depending on the `simulation` argument. Both share the same arguments:

| Argument | Description | Default |
|---|---|---|
| `simulation` | Use Gazebo simulation if true, real hardware if false. | `false` |
| `gui` | Start RViz2 (and the Gazebo client in simulation). | `true` |
| `debug` | Enable debug logs. | `false` |
| `can_port` | CAN port for VESC communication. | `can0` |
| `host_id` | Host CAN ID for VESC communication. | `45` |
| `use_POC2` | Use the POC2 URDF and settings (POC1 if false). | `true` |
| `use_qp_inria` | Use the Qontrol controller from INRIA instead of the `qp_solving` node. | `false` |
| `use_sim_time` | Use the simulated clock. | `true` |
| `use_actuator_interface` | Use the VESC interface to control the robot. Passed to the URDF, which does not use it at the moment. | `false` |
| `world_file` | Gazebo world from `explorer_gazebo/worlds` (simulation only). | `empty_world.world` |
| `robot_description_param` | Robot description (URDF), generated from `explorer_description/urdf/explorer.urdf.xacro` with the arguments above. | generated |
| `robot_semantic_srdf` | Robot semantic description (SRDF), generated from `explorer_description/urdf/explorer.srdf`. | generated |
| `mode_config_path` | Mode configuration YAML for `device_joystick` and the web GUI: a file name from `explorer_input_devices/config` or an absolute path. | `config_mode_0.yaml` |
| `led_status_config_path` | LED status configuration YAML for `command_node`: a file name from `explorer_user_interfaces_cpp/config` or an absolute path. | `led_status_mode_0.yaml` |

* **cartesian_control.launch.py:** Cartesian velocity control of the arm. With `use_qp_inria:=true`, spawns `qontrol_explorer` instead of `forward_position_controller`. Also starts the `rqt_armcontrol` GUI (if `gui:=true`) and the spacenav 3D mouse nodes.

     Additional argument

     - **`spacenav`** Start the spacenav 3D mouse nodes. Default: `True`.

* **joint_control.launch.py:** Joint position control of the arm. Starts `rqt_jointcontrol` GUI, a joystick driver with the Xbox gamepad settings, and the `xbox_gamepad_joint` node. 

     Additional argument

     - **`joy_backend`** Joystick driver publishing `sensor_msgs/Joy`: `joy` or `joy_linux`. Default: `joy`. (joy_linux could be used to prevent to reload Docker in case of device hotplug)

* **custom_controller_joint_control.launch.py:** Similar to `joint_control.launch.py` except it starts the `explorer_custom_controller`.

* **joint_control_with_gravity_compensation.launch.py:** Includes `joint_control.launch.py` on real hardware (`simulation:=false`) and adds the `gravity_compensation_node` of `explorer_controllers`, reading `/joint_states`.

* **standalone_camera.launch.py:** Starts only the `camera_ros` camera node.

     Arguments (passed to `camera_ros`, see its [documentation](https://github.com/christianrauch/camera_ros#static-camera-stream-configuration))

     - **`use_camera`** Start the camera node. Default: `True`.
     - **`camera_device`** Camera index or name. Default: `0`.
     - **`camera_role`** Stream role: `raw`, `still`, `video` or `viewfinder`. Default: `viewfinder`.
     - **`camera_format`** Pixel format supported by the camera. Default: auto.
     - **`camera_width`** Image width. Default: auto.
     - **`camera_height`** Image height. Default: auto.
     - **`camera_orientation`** Orientation in 90 degree steps: `0`, `90`, `180` or `270`. Default: `0`.
     - **`camera_info_url`** URL of a camera calibration YAML file. Default: `~/.ros/camera_info/$NAME.yaml`.
     - **`camera_use_node_time`** Use node time instead of the sensor timestamp in image headers. Default: `false`.