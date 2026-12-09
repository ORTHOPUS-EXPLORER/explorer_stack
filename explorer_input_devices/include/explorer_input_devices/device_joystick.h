/*
 *  device_joystick.h
 *  Copyright (C) 2025 Orthopus
 *  All rights reserved.
 */
#ifndef EXPLORER_INPUT_DEVICES_DEVICE_JOYSTICK_H
#define EXPLORER_INPUT_DEVICES_DEVICE_JOYSTICK_H

#include <Eigen/Dense>
#include <atomic>
#include <cmath>
#include <functional>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unordered_map>

#include "explorer_input_devices/button_handler.h"
#include "explorer_input_devices/device.h"
#include "explorer_input_devices/mode_config.h"
#include "explorer_msgs/msg/control_frame_selection.hpp"
#include "explorer_msgs/srv/set_speed_level.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "mode_config.h"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

/// @file
/// @brief Logic regarding device joystick interpretation

namespace input_device
{
/**
 * @brief Physical joystick device
 *
 * Turns a 2-axis / 1-button joystick into the Cartesian command the robot manager
 * expects, using button action meaning described by the mode YAML file.
 */
class DeviceJoystick : public Device
{
public:
  /**
   * @brief Load and validate the mode file (`mode_file` parameter), then start the control loop.
   *
   * Shuts down ROS if the mode file can't be loaded or is invalid.
   *
   * @param n ROS node used to access parameters.
   */
  explicit DeviceJoystick(rclcpp::Node::SharedPtr n);

private:
  // ROS callbacks
  void callback_joy_(const sensor_msgs::msg::Joy& msg);
  void callback_x_current_(const geometry_msgs::msg::Pose& msg);
  void callback_gripper_closure_direction_(const std_msgs::msg::String& msg);
  void callback_retract_status_(const std_msgs::msg::String& msg);

  void timer_callback_();

  void request_speed_level_change_(int delta);
  void publish_trajectory_velocity_(double velocity);
  void execute_behavior_(const AxisInfo& axis);
  float read_axis_value_(const AxisInfo& axis_info);

  void reset_velocities_();

  void complex_calculation_(const double rotation_speed_scale);

  void snake_calculation_(const double r2, const double k);

  // Behavior implementations
  void cartesian_linear_(const AxisInfo& axis_info);
  void cartesian_rotation_(const AxisInfo& axis_info);
  void joint_direct_(const AxisInfo& axis_info);
  void change_speed_(const AxisInfo& axis_info);
  void drink_(const AxisInfo& axis_info);
  void gripper_(const AxisInfo& axis_info);
  void lock_gripper_(const AxisInfo& axis_info);
  void complex_(const AxisInfo& axis_info);
  void cartesian_linear_gripper_(const AxisInfo& axis_info);
  void snake_(const AxisInfo& axis_info);
  void trajectory_control_(const AxisInfo& axis_info);

  // Publishers
  rclcpp::Publisher<explorer_msgs::msg::ControlFrameSelection>::SharedPtr frame_id_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_name_pub_;
  // True while the joystick is handled (as long as one button/joystick is used)
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_pub_;
  // Drive the trajectory retract/home mode
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr trajectory_velocity_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_lock_pub_;

  // Subscribers
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr x_current_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gripper_closure_direction_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr retract_status_sub_;

  rclcpp::Client<explorer_msgs::srv::SetSpeedLevel>::SharedPtr set_speed_level_client_;

  rclcpp::TimerBase::SharedPtr timer_;

  ButtonHandler button_handler_;

  ModeData data_;
  std::string current_mode_name_;
  std::unordered_map<ControlName, std::function<void(AxisInfo)>> control_behaviors_;

  /// Joystick state variables
  mutable std::mutex mutex_axis_;

  /// Raw joystick value (before smoothing)
  float axis_1_raw_ RCPPUTILS_TSA_GUARDED_BY(mutex_axis_) = 0.0f;
  /// Raw joystick value (before smoothing)
  float axis_2_raw_ RCPPUTILS_TSA_GUARDED_BY(mutex_axis_) = 0.0f;
  bool button_pressed_ RCPPUTILS_TSA_GUARDED_BY(mutex_axis_) = false;

  /// Raw stick deflection above which the joystick counts as handled
  float activity_deadzone_;

  /// Smoothed joystick value (computed once per timer cycle)
  float axis_1_smoothed_ = 0.0f;
  /// Smoothed joystick value (computed once per timer cycle)
  float axis_2_smoothed_ = 0.0f;

  int button_threshold_ms_;
  double sampling_period_;

  /// Last joystick value (used to prevent multiple speed level changes)
  float last_speed_axis_value_ = 0.0;
  float speed_change_threshold_;

  /// Complex mode (complex_X/Y controls)
  bool complex_mode_ = false;
  /// Complex mode: X velocity (World frame)
  double v_x_ = 0.0;
  /// Complex mode: Y velocity (World frame)
  double v_y_ = 0.0;
  /// Complex mode: gain on that vertical rotation (`rotation_speed_scale` axis param)
  double rotation_speed_scale_ = 1.0;

  /// Snake mode (snake_X/Y/Z controls)
  bool snake_mode_ = false;
  /// Snake mode: X translation velocity of end effector (World frame)
  double ve_x_ = 0.0;
  /// Snake mode: Y translation velocity of end effector (World frame)
  double ve_y_ = 0.0;
  /// Snake mode: Z translation velocity of end effector (World frame)
  double ve_z_ = 0.0;
  /// Snake mode: ratio scaling the rotation
  double r2_ = 1.0;
  /// Snake mode: maximum gain of that rotation
  double k_ = 0.5;

  bool gripper_lock_{false};

  bool lock_gripper_axis_active_{false};
  int lock_gripper_impulses_{0};

  std::chrono::steady_clock::time_point first_gripper_impulse_time_;

  /// Modified upon command_node's retract_status changes
  std::atomic<bool> locked_{true};

  /// Velocity messages
  geometry_msgs::msg::TwistStamped cartesian_vel_;
  double gripper_vel_ = 0.0;
  /// Trajectory velocity for the current cycle
  double trajectory_vel_ = 0.0;
  /// Last trajectory velocity sent (prevent repeated zeros)
  double last_trajectory_vel_ = 0.0;

  explorer_msgs::msg::ControlFrameSelection frame_id_;

  /// End effector pose (World frame)
  geometry_msgs::msg::Pose x_current_;
};
}  // namespace input_device

#endif
