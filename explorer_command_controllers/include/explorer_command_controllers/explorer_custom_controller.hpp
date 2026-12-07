// Copyright 2021 Stogl Robotics Consulting UG (haftungsbescrhänkt)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef EXPLORER_COMMAND_CONTROLLERS__CUSTOM_CONTROLLER_HPP_
#define EXPLORER_COMMAND_CONTROLLERS__CUSTOM_CONTROLLER_HPP_

#include <controller_interface/chainable_controller_interface.hpp>
#include <explorer_command_controllers/explorer_custom_controller_parameters.hpp>  // generated
#include <map>
#include <memory>
#include <orthopus_vesc_interfaces/srv/set_mode.hpp>
#include <rclcpp/time.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <string>
#include <vector>
#include <orthopus_vesc_interfaces/srv/set_mode.hpp>

#include "explorer_command_controllers/visibility_control.h"
#include "orthopus_vesc/common.hpp"
#include "orthopus_vesc/target.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/empty.hpp"

/// @file
/// @brief Joint-level ros2_control controller of the Explorer arm, chainable.

namespace explorer_command_controllers
{
/**
 * @brief Chainable ros2_control controller for effort, impedance, position and velocity control.
 *
 * Each joint listed in the `joints` parameter has its own settings (see
 * explorer_custom_controller_parameters.yaml): a control mode, the command and state interfaces to
 * claim, impedance gains and position limits.
 *
 * Commands come from three topics of `std_msgs/Float64MultiArray`, one value per joint:
 * - `~/effort/commands`
 * - `~/position/commands` (ignored while the controller is in chained mode)
 * - `~/velocity/commands`
 *
 * In chained mode, an upstream controller (e.g. `qontrol_explorer`) writes positions to the
 * reference interfaces exported by this controller, named `<joint>/<qp_interface_name>`.
 *
 * On real hardware, activation sets each actuator's mode and impedance gains through the
 * actuator interface topics and services. In simulation, effort and impedance modes fall back to
 * position, and only one command interface is claimed per joint (Gazebo limitation).
 */
class CustomController : public controller_interface::ChainableControllerInterface
{
public:
  /// @brief Construct an unconfigured controller. Setup is done in on_init().
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  CustomController() = default;

  /**
   * @brief Load the parameters and check them.
   *
   * Called once, when the controller manager loads the controller (e.g. by the spawner).
   * Interfaces aren't available yet.
   *
   * @return SUCCESS, or ERROR if the parameters can't be loaded, `joints` is empty or `joints`
   *         and `settings` don't have the same size.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::CallbackReturn on_init() override;

  /**
   * @brief List the command interfaces to claim, named `<joint>/<interface>`.
   *
   * Called several times by the controller manager: while configuring, and before activation to
   * know which interfaces to claim. Must only depend on the parameters.
   *
   * @return Individual configuration with the interface names.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  /**
   * @brief List the state interfaces to claim: each joint's `state_interface_names`, named
   *        `<joint>/<interface>`.
   *
   * Called several times, like command_interface_configuration().
   *
   * @return Individual configuration with the interface names.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  /**
   * @brief Create the command topic subscribers and the `~/printJoints` debug service.
   * @param previous_state Lifecycle state before the transition (unused).
   * @return Always SUCCESS.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @brief Configure each joint and bind it to its claimed interfaces.
   *
   * Called on activation, once the controller manager has claimed the interfaces listed by
   * command_interface_configuration() and state_interface_configuration().
   *
   * On real hardware, also sets each actuator's mode and impedance gains.
   *
   * @param previous_state Lifecycle state before the transition (unused).
   * @return SUCCESS, or ERROR if an actuator's mode couldn't be set.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @brief Release the joints and their interfaces.
   *
   * Called on deactivation. The controller manager releases the claimed interfaces afterwards.
   *
   * @param previous_state Lifecycle state before the transition (unused).
   * @return Always SUCCESS.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

  // EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  // controller_interface::return_type update_reference_from_subscribers(
  //   const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /**
   * @brief Export one position reference interface per joint, named
   *        `<joint>/<qp_interface_name>`, for an upstream controller to write to in chained mode.
   *
   * Called once by the controller manager while configuring, right after on_configure().
   *
   * @return The reference interfaces, backed by `reference_interfaces_`.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

  /**
   * @brief [real-time] Copy the last command of `~/position/commands` to the reference interfaces.
   *
   * Called in the real-time control loop at each cycle, before update_and_write_commands(), only
   * when the controller isn't in chained mode.
   *
   * @param time Current time (unused).
   * @param period Time since the last update (unused).
   * @return Always OK.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /**
   * @brief [real-time safe] Write the latest effort, position and velocity commands to each joint's interfaces.
   *
   * Effort and velocity come from their topics, position from the reference interfaces. 
   *
   * Called in the real-time control loop at each cycle, at the controller manager's
   * `update_rate`, between the hardware read and write.
   *
   * @param time Current time (unused).
   * @param period Time since the last update (unused).
   * @return Always OK.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /**
   * @brief Switch to or from chained mode.
   *
   * Called by the controller manager when an upstream controller using the reference interfaces
   * is activated (true) or deactivated (false).
   *
   * Clears the reference interfaces (to NaN) so no stale position is written. When leaving
   * chained mode, also discards the last command of `~/position/commands`.
   * @param chained_mode true when an upstream controller now writes the references.
   * @return Always true: switching is always accepted.
   */
  bool on_set_chained_mode(bool chained_mode) override;

protected:
  // override methods from ChainableControllerInterface
  // std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;
  // bool on_set_chained_mode(bool chained_mode) override;

private:
  /// Parameters generated by generate_parameter_library from the parameters YAML
  using Params = explorer_custom_controller::Params;
  using ParamListener = explorer_custom_controller::ParamListener;
  /// Message type of the command topics
  using SubscriptionMsg = std_msgs::msg::Float64MultiArray;

  /// @brief Command received on a topic, kept until the control loop reads it.
  struct ControllerInputCommand
  {
    /// One value per joint
    std::vector<double> data;
    /// Time the message was received
    rclcpp::Time timestamp;
  };

  /// @brief A claimed command interface of a joint and the value to write to it.
  struct ControllerJointControl
  {
    /// Claimed interface, nullptr until bound in on_activate()
    hardware_interface::LoanedCommandInterface* interface = nullptr;
    /// Next value to write, NaN when no command was received
    double command = std::numeric_limits<double>::quiet_NaN();
    /// Last value written, used to limit the position step
    double previous_command = std::numeric_limits<double>::quiet_NaN();
  };

  /// @brief A claimed state interface of a joint.
  struct ControllerJointState
  {
    /// Claimed interface, nullptr until bound in on_activate()
    hardware_interface::LoanedStateInterface* interface = nullptr;
    /// Last value read (currently not updated by the controller)
    double state = std::numeric_limits<double>::quiet_NaN();
  };

  /// @brief A controlled joint: its settings and the interfaces it uses, by type.
  struct ControllerJoint
  {
    /**
     * @brief Create the joint's command and state entries, not yet bound to interfaces.
     *
     * @param name Joint name. Must outlive this object (it refers to the parameters' key).
     * @param settings Joint settings. Must outlive this object.
     * @param mode Control mode of the joint, already adjusted for simulation.
     * @param simulation_enabled true when running in Gazebo.
     */
    ControllerJoint(
      const std::string& name, const struct Params::Settings::MapJoints& settings,
      orthopus::JointVariableType mode, bool simulation_enabled)
    : name(name), settings(settings), mode(mode)
    {
      if (simulation_enabled)
      {
        auto command_interface_mode = mode;
        // Only claim Position command interface in simulation mode (cannot claim both 3 interfaces with gazebo)
        if (mode == orthopus::JointVariableType::EFFORT)
        {
          command_interface_mode = orthopus::JointVariableType::POSITION;
        }
        joint_command_map[command_interface_mode] = ControllerJointControl();
        joint_state_map[command_interface_mode] = ControllerJointState();
        return;
      }

      for (const auto& command_interface_name : settings.command_interface_names)
      {
        auto command_interface_type =
          orthopus::JointVariableType_from_string(command_interface_name);
        joint_command_map[command_interface_type] = ControllerJointControl();
      }

      for (const auto& state_interface_name : settings.state_interface_names)
      {
        auto state_interface_type = orthopus::JointVariableType_from_string(state_interface_name);
        joint_state_map[state_interface_type] = ControllerJointState();
      }
    }

    /// Joint name
    const std::string& name;
    /// Joint settings from the parameters
    const struct Params::Settings::MapJoints& settings;
    /// Control mode of the joint
    orthopus::JointVariableType mode;
    /// Command interfaces of the joint, by type
    std::map<orthopus::JointVariableType, ControllerJointControl> joint_command_map;
    /// State interfaces of the joint, by type
    std::map<orthopus::JointVariableType, ControllerJointState> joint_state_map;
  };

  /**
   * @brief Ask the actuator of a joint to switch mode, through its `/explorer_<joint>/mode`
   *        service.
   * @param joint_name Name of the joint.
   * @param joint_mode Mode to set: effort, impedance, position or velocity.
   * @return true if the request was sent, false if the service isn't available.
   */
  bool set_joint_mode_(const std::string& joint_name, const std::string& joint_mode);

  /**
   * @brief Send impedance gains to the actuator of a joint, on its `/explorer_<joint>/config`
   *        topic.
   * @param joint_name Name of the joint.
   * @param damping Impedance damping.
   * @param stiffness Impedance stiffness.
   * @return Always true.
   */
  bool set_impedance_config_(const std::string& joint_name, float damping, float stiffness);

  /**
   * @brief Create the `~/effort/commands`, `~/position/commands` and `~/velocity/commands`
   *        subscribers.
   */
  void init_ros_subscribers_();

  /**
   * @brief Set the next command of one interface of a joint.
   * @param joint Joint to command.
   * @param joint_index Index of the joint, for the logs.
   * @param command_type Interface to command.
   * @param value Value to write.
   * @return true if set, false if the joint has no interface of that type.
   */
  bool apply_joint_input_value_(
    ControllerJoint& joint, size_t joint_index, orthopus::JointVariableType command_type,
    double value);

  /**
   * @brief Set the next command of one interface of a joint from a topic command.
   * @param joint Joint to command.
   * @param joint_index Index of the joint, also the index of its value in the command.
   * @param command_type Interface to command.
   * @param input_command Command received on the topic, possibly null.
   * @return true if set, false if there is no command or the joint has no interface of that type.
   */
  bool apply_joint_input_command_(
    ControllerJoint& joint, size_t joint_index, orthopus::JointVariableType command_type,
    const std::shared_ptr<ControllerInputCommand>& input_command);

  /**
   * @brief Build the name of a joint interface, `<joint>/<interface type>`.
   * @param joint_name Name of the joint.
   * @param interface_type Type of the interface.
   * @return The interface name.
   * @note Declared but not defined: the source uses a free function instead.
   */
  std::string build_interface_name_(
    const std::string& joint_name, orthopus::JointVariableType interface_type) const;

  /// @brief Write the joint's effort command to its effort interface, if ready.
  /// @param joint Joint to write.
  void write_effort_(ControllerJoint& joint);

  /**
   * @brief Write the joint's position command to its position interface, if ready.
   *
   * When `enable_limits` is set, the command is clamped to
   * [`position_command_min`, `position_command_max`] and its change from the previous command is
   * limited to `position_step_max`.
   *
   * @param joint Joint to write.
   */
  void write_position_(ControllerJoint& joint);

  /// @brief Write the joint's velocity command to its velocity interface, if ready.
  /// @param joint Joint to write.
  void write_velocity_(ControllerJoint& joint);

  /**
   * @brief Check that a command can be written to an interface of a joint.
   * @param joint Joint to check.
   * @param command_type Interface to check.
   * @return true if the joint has that interface, it is bound and its command isn't NaN.
   */
  bool is_command_ready_to_be_written_(
    const ControllerJoint& joint, orthopus::JointVariableType command_type);

  /**
   * @brief Set up one joint and add it to `joints_`.
   *
   * On real hardware, sets the actuator's mode (unless position) and its impedance gains. 
   * In simulation, effort and impedance modes fall back to position.
   *
   * @param joint_name Name of the joint.
   * @param settings Settings of the joint.
   * @return SUCCESS, or ERROR if the actuator's mode couldn't be set.
   */
  controller_interface::CallbackReturn apply_config_to_joint_(
    const std::string& joint_name,
    const explorer_custom_controller::Params::Settings::MapJoints& settings);

  /// @brief Bind each state entry of a joint to its claimed state interface. Logs missing ones.
  /// @param joint Joint to bind.
  void assign_joint_state_interface_list_(ControllerJoint& joint);

  /// @brief Bind each command entry of a joint to its claimed command interface. Logs missing ones.
  /// @param joint Joint to bind.
  void assign_joint_command_interface_list_(ControllerJoint& joint);

  /// Loads the controller parameters
  std::shared_ptr<ParamListener> param_listener_;
  /// Controller parameters
  Params params_;

  // Subscribers objects
  
  /// Subscriber of `~/effort/commands`
  rclcpp::Subscription<SubscriptionMsg>::SharedPtr effort_commands_subscriber_;
  /// Subscriber of `~/position/commands`
  rclcpp::Subscription<SubscriptionMsg>::SharedPtr position_commands_subscriber_;
  /// Subscriber of `~/velocity/commands`
  rclcpp::Subscription<SubscriptionMsg>::SharedPtr velocity_commands_subscriber_;

  // Publishers objects (only to retrieved response and prevent false warning)

  /// Joint mode service clients, kept alive until their answer arrives
  std::vector<std::shared_ptr<rclcpp::Client<orthopus_vesc_interfaces::srv::SetMode>>>
    set_mode_client_list_;

  // Real time buffers : store data coming from topics

  /// Last effort command, passed from the subscriber to the control loop
  realtime_tools::RealtimeBuffer<std::shared_ptr<ControllerInputCommand>>
    effort_commands_buffer_rt_;
  /// Last position command, passed from the subscriber to the control loop
  realtime_tools::RealtimeBuffer<std::shared_ptr<ControllerInputCommand>>
    position_commands_buffer_rt_;
  /// Last velocity command, passed from the subscriber to the control loop
  realtime_tools::RealtimeBuffer<std::shared_ptr<ControllerInputCommand>>
    velocity_commands_buffer_rt_;

  /// Controlled joints with their interfaces, filled in on_activate()
  std::vector<ControllerJoint> joints_;
  /// Node clock, used to throttle logs
  rclcpp::Clock::SharedPtr clock_;
  /// true while an upstream controller writes the position references
  std::atomic<bool> is_chained_;

  // DEBUG

  /// @brief Log each joint's interfaces and values at debug level (`~/printJoints` service).
  void print_joints_() const;
  /// Service that calls print_joints_()
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr print_joint_srv_;
};

}  // namespace explorer_command_controllers

#endif  // EXPLORER_COMMAND_CONTROLLERS__CUSTOM_CONTROLLER_HPP_
