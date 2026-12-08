
# Explorer Description

ROS 2 package providing the robot description of the **Explorer** robotic platform.

This package contains the URDF/Xacro descriptions, 3D meshes, joint definitions, and configurations required for robot visualization, simulation, and hardware integration.

## Features

- URDF/Xacro descriptions for POC1 and POC2.
- Robot kinematic and joint definitions.
- Visual and collision meshes.
- `ros2_control` configurations for hardware and simulation.
- Gazebo integration.
- RViz visualization.
- SRDF semantic robot description.

## Usage

### Visualize the robot

Launch the Explorer robot description in RViz with the joint sliders enabled:

```bash
ros2 launch explorer_description view_explorer.launch.py
```

### Select robot configuration

**POC1 (default):**

```bash
ros2 launch explorer_description view_explorer.launch.py use_POC2:=false
```

**POC2:**

```bash
ros2 launch explorer_description view_explorer.launch.py use_POC2:=true
```

### Launch without GUI

```bash
ros2 launch explorer_description view_explorer.launch.py gui:=false
```