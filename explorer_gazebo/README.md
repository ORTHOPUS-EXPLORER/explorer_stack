# explorer_gazebo

## Description

The `explorer_gazebo` package contains Gazebo simulation worlds used for the simulation of the Explorer robot.

These environments are designed for robot testing, development, and validation in a simulated environment without requiring the physical robot.

## Package Contents

The package contains Gazebo world files (`.sdf`) defining simulation environments, including:

- Environment layouts and structures
- Objects and obstacles
- Simulation scenes for robot testing

## Usage

To launch Gazebo with a specific world, use the following command:

```bash
ros2 launch ros_gz_sim gz_sim.launch.py \
    gz_args:="$(ros2 pkg prefix --share explorer_gazebo)/worlds/empty_world.world"
```

Replace empty_world.world with the desired world file.