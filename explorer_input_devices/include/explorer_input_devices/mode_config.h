/*
 *  mode_config.h
 *  Copyright (C) 2025 Orthopus
 *  All rights reserved.
 */
#ifndef EXPLORER_INPUT_DEVICES_MODE_CONFIG_H
#define EXPLORER_INPUT_DEVICES_MODE_CONFIG_H

#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

/**
 * @file
 * @brief Data model and parser for the joystick mode configuration YAML (config_mode_*.yaml).
 */

namespace input_device
{
/// Indicates a physical stick axis
/// (NONE means an axis entry is declared but inactive)
enum class JoystickAxis
{
  NONE,
  AX1,
  AX2
};

/// What a stick axis does in a given mode, `control_name` in the YAML
/// (NONE is an inactive axis)
enum class ControlName
{
  NONE,
  CARTESIAN_X,
  CARTESIAN_Y,
  CARTESIAN_Z,
  ROTATION_X,
  ROTATION_Y,
  ROTATION_Z,
  JOINT_6,
  CHANGE_SPEED,
  DRINK,
  GRIPPER,
  LOCK_GRIPPER,
  COMPLEX_X,
  COMPLEX_Y,
  GRIPPER_X,
  GRIPPER_Y,
  GRIPPER_Z,
  SNAKE_X,
  SNAKE_Y,
  SNAKE_Z,
  TRAJECTORY_CONTROL
};

/// YAML spelling of a control name ("cartesian_X", ...). NONE maps to the empty string.
std::string to_string(ControlName control);
/// YAML spelling of an axis ("ax1", "ax2"). NONE maps to the empty string.
std::string to_string(JoystickAxis axis);
/// Parse a YAML control name. @return std::nullopt if unknown (the empty string is NONE).
std::optional<ControlName> control_name_from_string(const std::string& text);
/// Parse a YAML axis name. @return std::nullopt if unknown (the empty string is NONE).
std::optional<JoystickAxis> joystick_axis_from_string(const std::string& text);

/// One entry of a mode's `axes`: what a stick axis does in this mode
struct AxisInfo
{
  /// What the axis controls
  ControlName control_name = ControlName::NONE;
  /// Stick axis used
  JoystickAxis joystick_axis = JoystickAxis::NONE;
  /// 1 or -1 to invert the axis (0 for an inactive axis)
  int direction;
  /// Multiplies the axis value (> 0, 0 for an inactive axis). Speed level is applied later.
  double scale;
  /// Exponential smoothing factor, in [0, 1] (1.0 = no smoothing, 0.1 = heavy smoothing)
  double smoothing_alpha = 1.0;
  /// Optional settings, depending on the control: `deadzone`, `rotation_speed_scale` (complex),
  /// `max_coupling_gain` and `modulation_ratio` (snake)
  std::map<std::string, double> params;
};

/// Modes to switch to on button clicks (mode names, empty for no action)
struct ButtonAction
{
  /// Mode switched to on a long click
  std::string long_click;
  /// Mode switched to on a short click
  std::string short_click;
};

/// A mode of `button_mappings`: the axes' behavior and the button transitions
struct ButtonMode
{
  /// Mode name, the key in `button_mappings`
  std::string name;
  /// Behavior of each stick axis in this mode
  std::vector<AxisInfo> axes;
  /// Mode transitions on button clicks
  ButtonAction buttons;
};

/// `mode_info` section: describes the configuration file as a whole
struct ModeInfo
{
  /// Configuration name (required)
  std::string name;
  /// Name shown to the user (required)
  std::string display_name;
  /// Free description
  std::string description;
};

/// Whole content of a mode configuration file
struct ModeData
{
  /// `mode_info` section
  ModeInfo mode_info;
  /// Mode active at startup: the first one of `button_mappings` in the file
  std::string initial_mode;
  /// Modes of `button_mappings`, by name
  std::unordered_map<std::string, ButtonMode> button_modes_map;
};

/**
  * @brief Parse a mode configuration file
  *
  * @param filename Path to the YAML file
  * @param error    Human readable error string on failure, empty otherwise
  * @return The parsed configuration, or std::nu llopt when the file cannot be opened or invalid config
  */
std::optional<ModeData> load_mode_data(const std::string& filename, std::string& error);

/**
  * @brief Check a parsed configuration for consistency
  *
  * @param data                 Configuration to check
  * @param valid_control_names  The control_name values the consuming device knows how to
  *                             execute. The config module owns the structural rules; the
  *                             device owns the vocabulary
  * @param error                Human readable error string on failure, empty otherwise
  * @return true when the configuration is correct
  */
bool validate_mode_data(
  const ModeData& data, const std::unordered_set<ControlName>& valid_control_names,
  std::string& error);

/**
  * @brief Find the mode having an axis with the given control.
  *
  * If several modes have it, which one is returned is unspecified (unordered map).
  *
  * @param data          Configuration to search
  * @param control_name  Control to look for
  * @return The mode, to be modified in place, or nullptr if no mode has this control
  */
ButtonMode* find_mode_by_control_name(ModeData& data, ControlName control_name);

}  // namespace input_device

#endif
