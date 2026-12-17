# Explorer messages

## Overview

ROS 2 messages and services shared by the packages of the Explorer arm from ORTHOPUS.

| Interface | Kind | Purpose |
|---|---|---|
| [`ControlFrameSelection`](msg/ControlFrameSelection.msg) | Message | Frames the Cartesian command is expressed in. |
| [`LedCommand`](msg/LedCommand.msg) | Message | Effects to play on the LED strip. |
| [`LedEffect`](msg/LedEffect.msg) | Message | Animation played on some LEDs. |
| [`LedColor`](msg/LedColor.msg) | Message | Colour of an RGBW LED. |
| [`LedState`](msg/LedState.msg) | Message | State of the LED node. |
| [`Pose`](srv/Pose.srv) | Service | Current end effector pose. |
| [`Float64`](srv/Float64.srv) | Service | Current joint positions. |
| [`SetSpeedLevel`](srv/SetSpeedLevel.srv) | Service | Set or shift the speed level. |

## Using the interfaces

Declare the dependency in `package.xml`:

```xml
<depend>explorer_msgs</depend>
```

In C++, `find_package(explorer_msgs REQUIRED)` in `CMakeLists.txt` and include the generated headers, e.g. `#include "explorer_msgs/msg/led_command.hpp"`. In Python, `from explorer_msgs.msg import LedCommand`.

Adding an interface: create the `.msg` / `.srv` file, add it to `rosidl_generate_interfaces` in [CMakeLists.txt](CMakeLists.txt), and document every field and constant in the file.

## Testing

The package has no tests: it only generates code. To check an interface after the build:

```bash
colcon build --packages-select explorer_msgs
source install/setup.bash
ros2 interface show explorer_msgs/msg/LedCommand
```

## Documentation

Each interface is documented in its [message](msg) or [service](srv) file, shown by `ros2 interface show`.
