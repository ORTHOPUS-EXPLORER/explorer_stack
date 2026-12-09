# Explorer joint utils

## Overview

Header-only library finding which robot "setup" publishes the joint states (Explorer arm alone, or on the wheelchair) and where each joint is in them, whatever the order they are published in.

| Header | Provides |
|---|---|
| [joint_mode_resolver.h](include/explorer_joint_utils/joint_mode_resolver.h) | `JointModeResolver`, `JointMode` |

## Usage

Declare the dependency in `package.xml` and `CMakeLists.txt`:

```xml
<depend>explorer_joint_utils</depend>
```

```cmake
find_package(explorer_joint_utils REQUIRED)
ament_target_dependencies(my_node explorer_joint_utils)
```

On the first joint state message:

```cpp
#include "explorer_joint_utils/joint_mode_resolver.h"

space_control::JointModeResolver resolver;
std::vector<size_t> joint_order;

const auto mode = resolver.detect_mode(msg.name, logger, "[my_node]");
if (mode != space_control::JointMode::INVALID &&
    resolver.build_joint_order(mode, msg.name, joint_order, logger, "[my_node]"))
{
  // msg.position[joint_order[i]] is the position of the i-th expected joint
}
```

In `FULL` mode, the wheelchair joints come first: the Explorer joints start at `expected_names_wheelchair().size()`.

## Documentation

The C++ API is documented in the [header](include/explorer_joint_utils/joint_mode_resolver.h), and included in the stack's Doxygen documentation (see the stack README, "C++ documentation").
