#ifndef EXPLORER_COMMAND_CONTROLLERS__POSITION_SATURATION_CONTROLLER_HPP_
#define EXPLORER_COMMAND_CONTROLLERS__POSITION_SATURATION_CONTROLLER_HPP_

#include <atomic>
#include <controller_interface/chainable_controller_interface.hpp>
#include <explorer_command_controllers/explorer_position_saturation_controller_parameters.hpp>  // generated
#include <memory>
#include <realtime_tools/realtime_buffer.hpp>
#include <string>
#include <vector>

#include "explorer_command_controllers/position_saturation.hpp"
#include "explorer_command_controllers/visibility_control.h"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace explorer_command_controllers
{
/**
 * @brief Limits the distance between the position command and the measured position of each joint.
 *
 * This distance grows when the arm is pushed away from its command in impedance ("soft") mode, by
 * hand or by contact. Limiting it limits how hard the arm pushes back.
 *
 * The controller sits between a position source and CustomController. The source is either:
 * - an upstream controller (e.g. `qontrol_explorer`) writing the reference interfaces, in chained
 *   mode
 * - the `~/position/commands` topic (e.g. output_integrator), otherwise
 *
 * The saturation itself is computed by PositionSaturation. This class only connects it to ROS.
 */
class PositionSaturationController : public controller_interface::ChainableControllerInterface
{
public:
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  PositionSaturationController() = default;

  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::CallbackReturn on_init() override;

  /**
   * @brief List the command interfaces to claim, named
   *        `<chained_controller_name>/<joint>/<command_interface_name>`.
   *
   * They belong to the downstream controller (e.g. CustomController), not to the hardware, so that
   * controller must be configured first.
   *
   * @return Individual configuration with the interface names.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @brief Start from a clean state: earlier references and persistent offsets are forgotten.
   *
   * Nothing is commanded until a new reference is received.
   *
   * @param previous_state Lifecycle state before the transition (unused).
   * @return Always SUCCESS.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;

  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @brief Export one position reference interface per joint, named
   *        `<joint>/<reference_interface_name>`, for an upstream controller to write to in chained
   *        mode.
   *
   * @return The reference interfaces, backed by `reference_interfaces_`.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

  /**
   * @brief [real-time] Copy the last command of `~/position/commands` to the reference interfaces.
   *
   * Called at each cycle, before update_and_write_commands(), only when the controller isn't in
   * chained mode.
   *
   * @param time Current time (unused).
   * @param period Time since the last update (unused).
   * @return Always OK.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /**
   * @brief [real-time] Saturate the references and write them to the downstream controller.
   *
   * Called at each cycle, in chained mode or not. Changes to the saturation parameters are applied
   * here, so they take effect without restarting the controller.
   *
   * @param time Current time (unused).
   * @param period Time since the last update (unused).
   * @return Always OK: a failed write only logs a warning.
   */
  EXPLORER_COMMAND_CONTROLLERS_PUBLIC
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /**
   * @brief Switch to or from chained mode.
   *
   * Earlier references and persistent offsets are forgotten, as they came from the previous
   * position source.
   *
   * @param chained_mode true when an upstream controller now writes the references.
   * @return Always true: switching is always accepted.
   */
  bool on_set_chained_mode(bool chained_mode) override;

private:
  using Params = explorer_position_saturation_controller::Params;
  using ParamListener = explorer_position_saturation_controller::ParamListener;
  using SubscriptionMsg = std_msgs::msg::Float64MultiArray;

  void reset_();
  [[nodiscard]] PositionSaturationConfig saturation_config_() const;

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;

  std::unique_ptr<PositionSaturation> saturation_;

  // Position commands from topic, only used when not in chained mode
  rclcpp::Subscription<SubscriptionMsg>::SharedPtr position_commands_subscriber_;
  realtime_tools::RealtimeBuffer<SubscriptionMsg::ConstSharedPtr> position_commands_buffer_rt_;
  std::atomic<bool> is_chained_{false};
};

}  // namespace explorer_command_controllers

#endif  // EXPLORER_COMMAND_CONTROLLERS__POSITION_SATURATION_CONTROLLER_HPP_
