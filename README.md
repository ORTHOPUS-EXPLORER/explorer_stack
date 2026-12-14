## ROS2 hardware interface for Explorer : Launch mode_0 

## Install

`explorer_stack` targets ROS 2 **Jazzy** and depends on a git submodule (`libs/orthopus_vesc`), so make sure submodules are checked out / up to date:
```
git submodule update --init --recursive
```

Then choose one of the proposed options below.

### Devcontainer (recommended)

This repository ships a ready-to-use [Dev Container](.devcontainer/devcontainer.json) for VS Code (or any [Dev Containers](https://containers.dev/)-compatible editor).

1. Install [Docker](https://docs.docker.com/engine/install/) (ubuntu: expect issues installing with snap, prefer install through apt) and the [Dev Containers extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers).
2. Open the workspace folder in VS Code and select **Reopen in Container**.
3. The container builds the workspace automatically on creation (`.devcontainer/build.sh`). Once it's up, jump to next section to launch the stack.

**Tips: package joy for joystick input management doesn't deals with hot plug in Docker container, use ros parameter 'joy_backend:=joy_linux' to circumvent this issue**

### Ready-to-use Docker image

Prebuilt image are hosted on Github Registry and available publicly here: `ghcr.io/orthopus-explorer/explorer_stack/dev:jazzy-latest`, it includes development packages (build tools, debugging) and ros2 dependencies defined in this project.

Pull & run:
```
docker pull ghcr.io/orthopus-explorer/explorer_stack/dev:jazzy-latest
docker run -it --network=host --privileged --ipc=host --ulimit rtprio=99 --ulimit memlock=-1  --device /dev/dri:/dev/dri  --device /dev/input:/dev/input -e DISPLAY="$DISPLAY" --volume=/tmp/.X11-unix:/tmp/.X11-unix ghcr.io/orthopus-explorer/explorer_stack/dev:jazzy-latest bash
```

Or build an image locally instead of pulling:
```
docker build --target explorer_dev -t explorer_stack:dev .
```

### Plain ROS 2 install (no Docker)

1. Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) on your machine.
2. Clone this repo (with submodules) into a ros2 colcon workspace, for example `~/ros2_ws/src/explorer_stack`.
3. Install dependencies and build:
```
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Once installed, continue with the CAN interface setup and launch commands below.

## Launch ros2 stack

### Robot

1. Setup hardware can interface 

```
modprobe vcan
ip link set can0 up type can bitrate 1000000
ip link set can0 txqueuelen 100
```

2. Launch with default parameter
```
ros2 launch explorer_user_interfaces_cpp mode_0.launch.py
```


### Simulation 

1. Setup virtual can interface for simulation

```
modprobe vcan
ip link add dev vcan0 type vcan
ip link set mtu 16 up dev vcan0
```

2. Launch with can_port parameter set
```
ros2 launch explorer_user_interfaces_cpp mode_0.launch.py can_port:=vcan0
```

### Launch files

Several other launch files are worth mentioning / using (format: package  launch_file):
- GUI with cartesian control: explorer_bringup cartesian_control.launch.py
- GUI with joints control: explorer_bringup joint_control.launch.py
- Mode 0 but with impedance control controller enabled: explorer_user_interfaces_cpp mode_0_impedance.launch.py

## Impedance control

This section describes impedance control capabilities and usage

### CAUTION

Impedance control can be dangerous and should be used carefully. Setting wrong stiffness / damping parameters can cause the robot to fall or oscillate.

The parameter "safety_imp_max_q_error" represents basically a tracking error for impedance mode (max difference between setpoint and measured position). It needs to be large enough so the robot can deflect under external forces (as expected in impedance control mode) without triggering an error. However, keeping it as low as possible given the chosen stiffness / damping parameter is  required to ensure safety.

In particular when powered by AC adapter, playing too hard with the robot in impedance mode can reiject current into the AC adapter, causing it to fail and drop power, causing one or more joints to reboot and the robot to fall. Make sure to test your setup with caution (safe environment, emergency stop in hand) and test a bit harder than nominal condition before starting working with impedance mode.

### Overview

![control scheme](scripts/run/impedance/Impedance_scheme.jpg)

This control scheme describes the impedance control scheme:

- setpoints (pos, vel (not used yet) and torque) are streamed over CAN
- Stiffness and daping gains are used to compute a target torque that simulates a physical spring and damper between the target angle and the actual angle -> this computes a target torque 
- A PID torque controller closed the loop with torque sensor and outputs current setpoint, ensuring the target torque is followed. This PID can be bypassed to perform torque control based on motor current.
- The current setpoint is computed given the handled by low-level current loop (FOC) to control motor phases mosfets.
- State from the robot is fed back to each controller
- If limits are enabled, limits reaction have an impact only near the end limits and it simulates a physical end stop, preventing the robot to cross the joints limits. it computes an extra component to torque setpoint and can be tuned. 

### Basic usage

1. Bringup the robot in a mode that uses custom_controller, such as:
```
ros2 launch explorer_bringup custom_controller_joint_control.launch.py
```
or
```
ros2 launch explorer_user_interfaces_cpp mode_0_impedance.launch.py
```

2. Deploy the robot (for mode_0 example) in position mode (default mode)

3. Once the robot is deployed and clear from obstacles, you can switch one or more joints to impedance mode:
All joints one by one from 6 to one
```
./scripts/run/impedance/imp_all.sh
```
or
```
./scripts/run/impedance/impN.sh
```

4. You can try the current based control (uses torque estimation and control from motor current, switching off torque sensor)
```
./scripts/run/impedance/bypass_torque_sensor.sh
```

5. You can switch back to position mode when needed

**CAUTION**: the joints might jump back to desired position very fast if current position is far from desired position.

```
./scripts/run/impedance/pos_all.sh
```

### Live update of stiffness / damping

The stiffness and damping parameters are set for each joint at bringup, based on explorer_bringup/config/explorer_custom_controller.yaml configuration

It is possible to live stream stiffness / damping parameters to adapt the impedance behavior from ROS - making it possible to control a cartesian stiffness / damping by updating joint stiffness / damping on the current robot configuration.

Each joint has its own config topic such as for joint 1:
```
name: /explorer_joint_1/config type: orthopus_vesc_interfaces/msg/Config
```

the parameters are sent over CAN to the actuators at 10Hz


### Gravity compensation / torque feed forward

In impedance control mode, effort interface can be used to send torque commands (can be used to peerform gravity compensation). The topic is also exposed

```
ros2 topic pub /explorer_custom_controller/effort/commands std_msgs/msg/Float64MultiArray "{data: [0.0,0.0,0.0,0.0,0.0,0.0]}"
```

gravity compensation node:
```
ros2 run explorer_controllers gravity_compensation_node
```

add payload/external force to gravity compensation:
```
ros2 topic pub --once /explorer_controllers/gravity_compensation/external_wrench geometry_msgs/msg/WrenchStamped "{header: {frame_id: 'tool0'}, wrench: {force: {x: 1.0, y: 2.0, z: -9.81}, torque: {x: 0.1, y: 0.0, z: -0.5}}}"
```

```
ros2 topic pub --once /explorer_controllers/gravity_compensation/external_wrench geometry_msgs/msg/WrenchStamped   "{header: {frame_id: 'tool0'}, wrench: {force: {z: -9.81}}}"
```

## Development / Code style

This project is using clang as [C++ linter](https://clang.llvm.org/extra/clang-tidy/) for code static analysis / good practice enforcer and as [C++ code formatter](https://clang.llvm.org/docs/ClangFormat.html), you could have a look here at their configuration here : [linting](.clang-format) and [formatter](.clang-tidy).

For Python code, we're using [ruff](https://github.com/astral-sh/ruff) as linter and formatter, check [ruff.toml](ruff.toml) file for its configuration.

### C++ documentation (Doxygen)

The C++ API documentation is generated with [Doxygen](https://www.doxygen.nl/) from the configuration in [docs/Doxyfile](docs/Doxyfile). The dev image already contains `doxygen` and `graphviz`. Outside Docker, install them with `sudo apt install doxygen graphviz`.

Generate the documentation:
```
build_doc
```
Generate it and preview it in a browser on http://localhost:8000 (`Ctrl+C` to stop):
```
build_doc --serve        # or: build_doc --serve 8080
```
Outside the dev container, run `doxygen docs/Doxyfile` from the `explorer_stack` folder, then open `docs/doxygen/html/index.html`.

The HTML lands in `docs/doxygen/html/` (git-ignored), and Doxygen warnings go to `docs/doxygen/warnings.log`.

On every push to `master` (or manual trigger), the [deploy-doc](.github/workflows/deploy-doc.yml) workflow rebuilds the doxygen documentation and host it as repository's GitHub Pages site.

What gets documented:
- Every C++ header and source in the stack's own packages, along with their markdown files. This README is the main page.
- Classes and functions appear even without a doc comment (`EXTRACT_ALL`). Add comments to make their pages useful.
- Tests, build folders, Python packages and third-party code (`qpOASES`, `vescpp`) are excluded. Adjust `EXCLUDE_PATTERNS` in the Doxyfile to change that.

Document code with Doxygen comments in headers, for example:
```cpp
/// @brief Sends the reference command to one actuator.
/// @param board_id CAN ID of the target actuator.
/// @return true if the CAN frame was written.
bool send_command(uint8_t board_id);
```

#### Documentation check before each commit
The hook is OPTIONAL and OFF by DEFAULT, including in the devcontainer.

A shared git hook, [.githooks/pre-commit](.githooks/pre-commit), refuses a commit when a staged C++ header (`.h`/`.hpp`) has undocumented classes, functions, members or enums, or doc comments that don't match the code (for example a wrong `@param` name). It lists each problem with its file and line.

- **What is checked:** only the headers in the commit, in their staged version. Untouched files aren't checked. Once you edit a header, though, all of it must be documented, including code that was already there. Tests and third-party code are skipped.
- **Requires `doxygen`,** which the devcontainer image already contains.

To turn it on in your clone, run once from the `explorer_stack` folder:
```
git config core.hooksPath .githooks
```
To turn it off again: `git config --unset core.hooksPath`. To skip the check for one commit: `git commit --no-verify`.

#### Documentation check on pull requests

The [Check C++ documentation](.github/workflows/check-cpp-doc.yml) workflow runs the same check on every pull request. It covers the headers changed in the PR and fails if any of them isn't fully documented. Each problem is also annotated on its line in the PR's "Files changed" tab.

You can also start it manually from the repository's Actions tab, on any branch. By default it compares with the default branch; the `base` input sets another branch.

Both the hook and the workflow use [scripts/check_cpp_doc.sh](scripts/check_cpp_doc.sh), which you can also run yourself:
```
scripts/check_cpp_doc.sh --staged          # headers staged for commit
scripts/check_cpp_doc.sh origin/master     # headers changed since origin/master
```
To require private members to be documented too, set `CHECK_PRIVATE=YES` in that script.
