
#ifndef XBOX_GAMEPAD_JOINT_H
#define XBOX_GAMEPAD_JOINT_H

#include <chrono>
#include <functional>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

using namespace std::chrono_literals;

namespace explorer_input_devices
{
class JoystickInput
{
public:
  JoystickInput(rclcpp::Node::SharedPtr n);

private:
  rclcpp::Node::SharedPtr n_;

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr dq_pub_;

  std_msgs::msg::Float64MultiArray dq_;

  double scale;

  void callback_input(const sensor_msgs::msg::Joy& msg);
};
}  // namespace explorer_input_devices
#endif