#include <controller_manager_msgs/srv/detail/list_controllers__struct.hpp>
#include <string>
#include <vector>

#include "controller_manager_msgs/srv/list_controllers.h"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "rclcpp/rclcpp.hpp"

/// @file
/// @brief Provides a class that manages ros2 control controller switch

namespace space_control
{

/**
  * \brief Client of the /controller_manager services, manages switch and list ros2_control controllers.
  *
  * The returned futures are fulfilled by the service response callback, run by the executor
  * spinning \p node. Waiting on them from a callback of that same executor deadlocks, you must wait from
  * another thread.
  */
class ControllerManagerWrapper
{
public:
  /// Blocks until the controller_manager services are available (or ROS shuts down)
  explicit ControllerManagerWrapper(rclcpp::Node::SharedPtr node);

  /**
    * \brief Deactivate \p stop and activate \p start in a single switch.
    *
    * Strict (the whole switch fails if any controller can't be switched), activated as soon as
    * possible, 5 s timeout.
    * \return true once the switch succeeded, false if the controller_manager refused it
    */
  std::future<bool> switch_controller_async(
    const std::vector<std::string>& stop, const std::vector<std::string>& start);

  /**
    * \brief Names of the controllers matching every filter given, a filter left empty matches all.
    * \param state_filter controller state, e.g. "active" or "inactive"
    * \param with_command_interface whether the controller claims command interfaces
    * \param with_state_interface whether the controller requires state interfaces
    */
  std::future<std::vector<std::string>> get_controller_list(
    const std::optional<std::string> &state_filter, std::optional<bool> with_command_interface,
    std::optional<bool> with_state_interface);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr
    switch_controller_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_controllers_client_;
};

}  // namespace space_control