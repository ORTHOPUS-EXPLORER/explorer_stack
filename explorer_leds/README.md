# Explorer LEDs

## Overview

Node playing LED animations (solid, fade, blink, alternate, breathe, flash, chase) on the SK6812 LED strip of the Explorer arm from ORTHOPUS, wired to the SPI of a Radxa Zero 3W. It also shows the robot state on the strip: when the robot isn't ready or stops sending its heartbeat, a pattern from the strip config replaces the commanded effects.

| Executable | Node name | Started by |
|---|---|---|
| `led_node` | `led_node` | `leds.launch.py` of `explorer_leds`, default command of the `Dockerfile.leds` image |

`command_node` of `explorer_user_interfaces_cpp` publishes the heartbeat and LED status commands. The web GUI (`explorer_user_interfaces_web`) listens to the same commands to show the LEDs on screen.

The node runs on the Radxa Zero 3W, in the image built from [Dockerfile.leds](../Dockerfile.leds) (see the file header for the build and run commands).

## led_node

Receives LED commands, plays one animation per LED and sends the resulting frame to the strip at `update_rate_hz`. Each command lists effects, each one applied to some LEDs (see [explorer_msgs/LedCommand](../explorer_msgs/msg/LedCommand.msg)). Effects are applied in order, a later one overriding an earlier one on the LEDs they share. A command with any invalid effect is ignored as a whole.

* Sending the effect already playing on a LED doesn't restart it, so publishers can send their command again as often as they want.
* `flash_once` plays once over the current effect, which then resumes. It is only accepted on the flash topic, so it never replaces the latched status.
* Repeating modes (`blink`, `alternate`, `breathe`, `chase`) are capped at 3 Hz: faster flashing can trigger photosensitive seizures.

The robot state, from the heartbeat, overrides the commanded effects on every LED:

| Robot state | LEDs |
|---|---|
| Heartbeat `true` | Commanded effects. |
| Heartbeat `false` | `not_ready` pattern of the strip config. |
| No heartbeat for `watchdog_timeout_seconds` | `lost_communication` pattern of the strip config. |

The node starts in `INIT`, opens the hardware at the first update and goes `READY`. After 3 consecutive write failures, or if the hardware can't be opened, it goes `ERROR` and retries opening at every update. An invalid strip config also puts it in `ERROR`, until restarted, and commands are then ignored.

### Parameters

| Parameter | Description | Default |
|---|---|---|
| `simulation` | Receive and play commands without sending them to any hardware. | `false` |
| `strip_config_file` | Path of the strip config (see [Strip config](#strip-config)). | `share/explorer_leds/config/led_strip.yaml` |
| `command_topic` | Topic of the LED status commands. | `/explorer_leds/command` |
| `flash_topic` | Topic of the `flash_once` commands. | `/explorer_leds/flash` |
| `heartbeat_topic` | Topic of the robot heartbeat. | `/command_node/ready` |
| `state_topic` | Topic of the node state. | `/explorer_leds/state` |
| `update_rate_hz` | Rate the frame is computed and sent at (Hz). | `50.0` |
| `watchdog_timeout_seconds` | Time without heartbeat after which communication is considered lost (s). Disabled when <= 0. | `0.5` (`1.0` in the launch file) |

### Launch arguments

`leds.launch.py` sets the parameters above, and exposes:

* **`simulation`** Same as the parameter. Default `false`.
* **`strip_config`** Path of the strip config. Default [led_strip.yaml](config/led_strip.yaml).

### Subscribed topics

* **`<command_topic>`** (`explorer_msgs/LedCommand`, latched) Status of the LEDs. `flash_once` is refused there.
* **`<flash_topic>`** (`explorer_msgs/LedCommand`) `flash_once` effects only, played over the status.
* **`<heartbeat_topic>`** (`std_msgs/Bool`) Periodic readiness of the robot.

### Published topics

* **`<state_topic>`** (`explorer_msgs/LedState`, latched) Node state (`INIT`, `READY`, `ERROR`) and why it is in `ERROR`. Published when it changes.

### Publishing a command

The command topic is latched: publish with `TRANSIENT_LOCAL` durability, so a LED node started later still gets the current status. A publisher with the default (volatile) durability is incompatible and never received. In C++, use `explorer_leds::led_command_qos()` from [led_qos.h](include/explorer_leds/led_qos.h).

Only the last command of each publisher is replayed to a LED node started later: a command must describe every LED its publisher controls, not only the ones that changed.

```bash
# Every LED breathing blue
ros2 topic pub --once --qos-durability transient_local /explorer_leds/command explorer_msgs/msg/LedCommand \
  "{effects: [{mode: breathe, speed: 0.5, colors: [{b: 1.0}], intensities: [1.0], min_level: 0.2}]}"

# Green flash on LEDs 0 to 3, over the current status
ros2 topic pub --once /explorer_leds/flash explorer_msgs/msg/LedCommand \
  "{effects: [{leds: [0, 1, 2, 3], mode: flash_once, speed: 2.0, colors: [{g: 1.0}], intensities: [1.0]}]}"
```

### Modes

Each effect (`explorer_msgs/LedEffect`) has a mode, a speed (Hz), colours (`r`, `g`, `b`, `w` in [0, 1]), one intensity per colour in [0, 1] and, for `breathe`, a `min_level`. An empty `leds` list means every LED.

| Mode | Colours | Action | `speed` |
|---|---|---|---|
| `off` | ignored | LEDs off. | ignored |
| `solid` | 1 | Steady colour. | ignored |
| `fade_in` | 1 | Ramps from off up to the colour, then holds it. | 1 / fade duration |
| `fade_out` | 1 | Ramps from the colour down to off, then stays off. | 1 / fade duration |
| `blink` | 1 | Colour on and off. | On/off cycles per second |
| `alternate` | >= 2 | Cycles through the colours in order. | Colour changes per second |
| `breathe` | 1 | Smoothly rises from `min_level` to the colour and back. | Breaths per second |
| `flash_once` | 1 | Shows the colour once over the current effect. Flash topic only. | 1 / flash duration |
| `chase` | 1 to LED count | Colours move one LED forward at each step along `leds`, in the order listed, wrapping around. The first colour leads. | Steps per second |

## Config files

All files are installed to `share/explorer_leds/config`.

* **led_strip.yaml:** Gripper strip: 16 RGBW LEDs on `/dev/spidev3.0` (SPI3, pin 19), brightness is capped.

## Strip config

One file per strip, read at startup.

```yaml
# Required
spi_device: /dev/spidev3.0  # SPI device the strip data line is wired to
led_count: 16

# Optional
rgbw: true                  # RGBW strip. false (default): white is made with red, green and blue
max_brightness: 0.6         # Cap applied to every colour in [0, 1], for the power budget (default 1.0)

# Required, shown on every LED instead of the commanded effects.
# Same fields as an effect, colours as [r, g, b] or [r, g, b, w]. flash_once and chase are refused
lost_communication:         # No heartbeat for watchdog_timeout_seconds
  mode: solid
  colors: [[1, 0, 0]]
  intensities: [1]
not_ready:                  # Heartbeat false
  mode: breathe
  speed: 2
  colors: [[1, 0.5, 0]]
  intensities: [1]
  min_level: 0.4
```

## Hardware

The SK6812 bits are encoded on the SPI MOSI line, clocked at 3.2 MHz: 4 SPI bits per LED bit (`1` -> `1100`, `0` -> `1000`). Each frame starts with a 300 µs reset and ends with a 150 µs latch. Colours are scaled by `max_brightness`, gamma corrected (2.2) and sent in the strip order: green, red, blue, then white on RGBW strips. On RGB strips, white is added to red, green and blue.

## Testing

If you wanna launch unit test files:

```bash
colcon build --packages-up-to explorer_leds
colcon test --packages-select explorer_leds
colcon test-result --test-result-base build/explorer_leds --verbose
```

## Documentation

The C++ API is documented in the [headers](include/explorer_leds), and included in the stack's Doxygen documentation (see the stack README, "C++ documentation").
