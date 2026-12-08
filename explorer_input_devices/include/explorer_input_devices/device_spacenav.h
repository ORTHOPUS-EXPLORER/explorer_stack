/*
 *  device_spacenav.h
 *  Copyright (C) 2022 Orthopus
 *  All rights reserved.
 */
#ifndef EXPLORER_INPUT_DEVICES_DEVICE_SPACENAV_H
#define EXPLORER_INPUT_DEVICES_DEVICE_SPACENAV_H

#include <rclcpp/rclcpp.hpp>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/int64.hpp"

#include <explorer_input_devices/device.h>

/// @file
/// @brief Logic regarding device spacenav interpretation

namespace input_device
{
/**
 * @brief Handle spacenav input device to control the robot
 *
 * Process spacenav_node topic (spacenav/joy) to control robot. The left / right buttons
 * open / close the gripper while held. */
class DeviceSpacenav : public Device
{
public:
  /**
   * @param node ROS node used to access parameters.
   */
  DeviceSpacenav(rclcpp::Node::SharedPtr node);

private:
  /// Axes used, set from the GUI (`spacemouse_select` topic): 0 all, 1 translation only,
  /// 2 rotation only, 3 translation and Z rotation. Other values reset it to 0.
  int control_mode_select_;
  double debounce_button_time_;
  rclcpp::Time debounce_button_left_, debounce_button_right_;
  /// 1 when the left button press is taken into account this message (pressed and its
  /// debounce time elapsed), 0 otherwise. Opens the gripper.
  int button_left_;
  /// Same as button_left_, for the right button. Closes the gripper.
  int button_right_;
  /// Translation deadband, in [0, 1): spacenav_node reports translation axes smaller than this
  /// as 0, so sensor noise and small unintended touches don't move the robot when the device is
  /// at rest. Equal to spacenav_node's `static_trans_deadband` parameter: the axes are
  /// multiplied by 1 / (1 - deadband) so that a full deflection still gives 1.
  double static_trans_deadband_;
  /// Rotation deadband, same as static_trans_deadband_ for the rotation axes
  /// (`static_rot_deadband` parameter of spacenav_node)
  double static_rot_deadband_;
  /// Last translation axis values used, after control_mode_select_ filtering. The command is
  /// the value squared (sign kept) for finer control near the center. Also compared with the
  /// next message to stop publishing once the device stays still.
  double trans_x_, trans_y_, trans_z_;
  /// Last rotation axis values used, same as the translation ones
  double rot_x_, rot_y_, rot_z_;

  // Control mode selection is specific to the spacemouse, so it is owned here rather
  // than by Device.
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr select_sub_;

  bool spacenav_is_stopped_ = false;
  bool spacenav_is_stopped_prev_ = false;

  void callback_joy_(const sensor_msgs::msg::Joy::SharedPtr msg);
  void callback_spacemouse_select_(const std_msgs::msg::Int64::SharedPtr msg);
  void process_buttons_(const sensor_msgs::msg::Joy::SharedPtr msg);
  void debounce_buttons_(const sensor_msgs::msg::Joy::SharedPtr &msg, const int button_id, rclcpp::Time& debounce_timer_ptr,
                        int& button_value_ptr);
  void update_gripper_command_();
  void update_control_mode_();
};
}
#endif