# Explorer user interfaces (web)

## Overview

Web GUI of the Explorer arm from ORTHOPUS: shows the robot state (mode, speed level, retract status, joint states, LEDs, camera) in a browser, and lets the user choose the gripper closure direction.

| Executable | Node name | Started by |
|---|---|---|
| `web_gui_node` | `web_gui_node` | `web_gui.launch.py` of `explorer_user_interfaces_web`, robot launch files of `explorer_bringup` |
| `keyboard_to_joy` | `keyboard_to_joy` | Manually, for testing without a joystick |

## web_gui_node

Runs a FastAPI web server (in its own thread) next to the ROS node. ROS updates are pushed to every connected page over a WebSocket. A page connecting later first receives the current state.

### Parameters

| Parameter | Description | Default |
|---|---|---|
| `host` | Address the web server listens on. | `0.0.0.0` |
| `port` | Port of the web server. | `8080` |
| `mode_config_path` | Mode file of the input device, used to show the controls of each mode. | `""` (`config_mode_0.yaml` of `explorer_input_devices` in the launch file) |
| `camera_topic` | Camera topic shown on the page. | `/camera/image_raw/compressed` |

### Launch

Start the node alone, then open `http://<host>:8080`:

```bash
ros2 launch explorer_user_interfaces_web web_gui.launch.py
```

### Subscribed topics

* **`/command_node/mode_name`** (`std_msgs/String`) Input device mode.
* **`/command_node/speed_level`** (`std_msgs/Int32`, latched) Speed level.
* **`/command_node/retract_status`** (`std_msgs/String`, latched) Retract status.
* **`/explorer_joint_<1-6>/state`** (`orthopus_vesc_interfaces/State`) Joint states.
* **`/explorer_input_devices/joystick/gripper_lock`** (`std_msgs/Bool`) Gripper lock.
* **`/explorer_leds/command`** (`explorer_msgs/LedCommand`, latched) LED status, shown on the LED ring of the page.
* **`/explorer_leds/flash`** (`explorer_msgs/LedCommand`) LED flashes.
* **`<camera_topic>`** (`sensor_msgs/CompressedImage`) Camera frames.

### Published topics

* **`/gripper/closure_direction`** (`std_msgs/String`) Gripper closure direction chosen on the page: `avant`, `arriere`, `gauche` or `droite`.

### Web endpoints

* **`/`** GUI page.
* **`/api/status`** Mode, speed level and retract status, as JSON.
* **`/ws`** WebSocket of the state updates, and of the gripper closure direction sent by the page.
* **`/ws/camera`** WebSocket of the camera frames (compressed image bytes).

## keyboard_to_joy

Publishes a `sensor_msgs/Joy` on `joy` at 20 Hz from the keyboard, emulating a 2-axis / 1-button joystick: arrow keys for the axes, `A` for the button.

```bash
ros2 run explorer_user_interfaces_web keyboard_to_joy
```

## Testing

From the workspace root:

```bash
colcon build --packages-select explorer_user_interfaces_web
colcon test --packages-select explorer_user_interfaces_web
colcon test-result --test-result-base build/explorer_user_interfaces_web --verbose
```

## Documentation

The Python code is documented with docstrings in [explorer_user_interfaces_web](explorer_user_interfaces_web).
