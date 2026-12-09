
#ifndef XBOX_GAMEPAD_JOINT_H
#define XBOX_GAMEPAD_JOINT_H

#include <chrono>
#include <functional>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

using namespace std::chrono_literals;

/// @file
/// @brief Logic regarding xbox joystick input retrieval

namespace space_control
{
/**
 * @brief Joint velocity control of the arm with an Xbox gamepad.
 *
 * Turns each sensor_msgs/Joy message of `/joy` into 7 joint velocities (6 arm joints and the
 * gripper), published on `/explorer_input_devices/xbox_gamepad_joint/dq_output`. Joint 1 uses
 * the triggers, the other joints the sticks and the D-pad.
 */
class JoystickInput
{
public:
  /**
   * @brief Construct a new Joystick Input object
   * 
   * @param n ROS node
   */
  JoystickInput(rclcpp::Node::SharedPtr n);

private:
  /// Handle input joystick 'joy' message
  void callback_input(const sensor_msgs::msg::Joy& msg);

  rclcpp::Node::SharedPtr n_;

  // ROS Subscriber(s)
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

  // ROS Publisher(s)
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr dq_pub_;

  /// Joint velocity command (dq): joints 1 to 6 then the gripper, scaled by `scale`.
  /// Filled from each Joy message and published on dq_pub_
  std_msgs::msg::Float64MultiArray dq_;

  double scale;
};
}  // namespace space_control
#endif