#pragma once

#include <realtime_tools/realtime_publisher.hpp>

#include <memory>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "hardware_interface/actuator_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "orthopus_vesc/host.hpp"
#include "orthopus_vesc_interface/visibility_control.h"
#include "orthopus_vesc_interfaces/msg/config.hpp"
#include "orthopus_vesc_interfaces/msg/state.hpp"
#include "orthopus_vesc_interfaces/srv/cmd.hpp"
#include "orthopus_vesc_interfaces/srv/dev.hpp"
#include "orthopus_vesc_interfaces/srv/set_mode.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

/// @file
/// @brief ros2_control hardware interface for Orthopus actuators (VESC-based boards over CAN).

namespace orthopus_ros
{
/// ros2_control ActuatorInterface that drives one Orthopus target (VESC board) over CAN.
///
/// The command and state interfaces point straight into the orthopus::VESCTarget::joint_t
/// `refs` / `meas` values. read() and write() don't make the CAN communication themselves: orthopus::VESCHost
/// streams references and receives measures in its own threads. read() and write() only watch
/// for stale feedback, feed the command watchdog and check CAN write errors.
///
/// Every instance shares one process-wide orthopus::VESCHost (one CAN port). The first instance
/// to be initialized creates it, using its own `host_id` / stream rate parameters.
///
/// Hardware parameters (URDF `<ros2_control><hardware><param>`):
/// - `can_port` (required): CAN interface name. A name starting with 'v' (e.g. `vcan0`) selects
///   virtual CAN: simulated responses, no firmware check, no wait for measures on activation.
/// - `can_id` (required): CAN id of the target board.
/// - VESCHost parameters, required only for the instance that creates the VESCHost (ignored by
///   the others):
///   - `host_id`: CAN id of the host.
///   - `rt_stream_rate` (Hz): realtime references stream rate (250 if it cannot be parsed).
///   - `aux_servo_stream_rate` (Hz): auxiliary servo stream rate (50 if it cannot be parsed).
///   - `aux_config_stream_rate` (Hz): config stream rate (10 if it cannot be parsed).
/// - `default_mode` (optional, default "off"): control mode applied on activation, one of
///   "position", "velocity", "effort", "impedance", "custom", "off".
/// - `can_write_fail_threshold` (optional, default 5): see `can_write_failures_threshold_`.
/// - `debug` (optional): "true" sets the "VESCInterface" logger to DEBUG on configure.
///
/// ROS interfaces (created on configure, relative to the controller manager node):
/// - `~/mode` (srv SetMode): set the control mode of a joint and enable its reference stream.
/// - `~/command` (srv Cmd): send a terminal command to the board and return its printed output.
/// - `~/dev` (srv Dev): debug placeholder, only logs the VESCHost pointer.
/// - `~/config` (sub Config): impedance control damping / stiffness of the main joint.
/// - `~/state` (pub State, transient local): state / error / mode text, published whenever the
///   board status word changes.
class VESCInterface : public hardware_interface::ActuatorInterface
{
public:
  VESCInterface() = default;
  virtual ~VESCInterface() = default;

  RCLCPP_SHARED_PTR_DEFINITIONS(VESCInterface)

  /// Read the hardware parameters, get / create the shared VESCHost and add the target to it.
  /// It also checks that every URDF joint and interface exists on the target, and builds the
  /// state interfaces.
  ///
  /// @return ERROR if a required parameter is missing or invalid, the board does not answer, or
  ///         a joint/interface is unknown to the target.
  ORTHOPUS_ROS_PUBLIC
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& info) override;

  /// Apply the `debug` parameter and create the ROS services, subscriber and publisher (see the
  /// class description). Then publish the current joint state once.
  /// @throws std::runtime_error if `debug` is "true" and the logger level cannot be set.
  ORTHOPUS_ROS_PUBLIC
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  /// @return the state interfaces built in on_init(), pointing to the target joints' `meas`.
  ORTHOPUS_ROS_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  /// @return one command interface for every `refs` entry of every joint in use, not only the
  ///         ones declared in the URDF.
  ORTHOPUS_ROS_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  /// Accept every switch: no check is made yet.
  ORTHOPUS_ROS_PUBLIC
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string>& start_if, const std::vector<std::string>& stop_if) override;

  /// Set the `in_use` flag of the matching target refs: false for `stop_if`, then true for
  /// `start_if` (names are "JOINT/INTERFACE").
  /// This does not change the control mode of the board: use the `~/mode` service or
  /// `default_mode` for that.
  ORTHOPUS_ROS_PUBLIC
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string>& start_if, const std::vector<std::string>& stop_if) override;

  /// On real CAN, wait for a fresh measure (up to 1 s), then reset the refs (see init_refs_()).
  /// Then apply `default_mode_` to every joint in use and enable its stream.
  /// @return ERROR if no fresh measure arrives in time.
  ORTHOPUS_ROS_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;

  /// Put every joint in use in OFF mode and stop its stream. Velocity and effort refs are set
  /// to 0 and the position ref holds the last measured position.
  ORTHOPUS_ROS_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

  /// Check that measures are still coming in. Measures themselves are written into the state
  /// interfaces by the VESCHost RX thread.
  /// @return ERROR if no measure has been received for more than 400 ms (a throttled warning is
  ///         logged after 200 ms). There is no check before the first measure is received.
  ORTHOPUS_ROS_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /// Feed the command watchdog (`last_command_timepoint`) of every joint in use. The refs are
  /// sent asynchronously by the VESCHost TX thread, which stops a joint if this is not called.
  /// @return ERROR if a joint has reached `can_write_failures_threshold_` consecutive CAN
  ///         write failures.
  ORTHOPUS_ROS_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /// One line printed by the board (terminal output), with its reception time.
  struct printMsg_t
  {
    rclcpp::Time time;  ///< Reception time
    std::string str;    ///< Printed text
  };

private:
  /// Debug helpers: log the content of the HardwareInfo parsed from the URDF (currently unused).
  void print_hardware_info_(const hardware_interface::HardwareInfo& info);
  void print_component_info_(const hardware_interface::ComponentInfo& info, size_t i);
  void print_interface_info_(const hardware_interface::InterfaceInfo& info, size_t i);
  void print_transmission_info_(const hardware_interface::TransmissionInfo& info, size_t i);
  void print_parameters_(const std::unordered_map<std::string, std::string>& params);
  /// Copy the impedance damping / stiffness from `~/config` into the main joint. The host
  /// sends them on its config stream.
  void callback_config_(const orthopus_vesc_interfaces::msg::Config& msg);
  /// Busy-wait (up to 1 s) for a measure received, also accepted if at most received 10 ms before the call.
  /// @return ERROR on timeout.
  CallbackReturn wait_can_data_();
  /// Reset the main joint refs to 0 and release them (`in_use` = false). The position ref is
  /// set to the measured position, if any, so the joint does not jump on the first command.
  void init_refs_();
  /// Publish the decoded `status` word on `~/state`. It does nothing before on_configure().
  /// It can be called from the CAN RX thread (status_changed_cb).
  void publish_joint_state_(const std::string& joint_name, uint16_t status);

  /// Capture of the board's printed lines for the `~/command` service
  rclcpp::Time print_buf_start_{0};
  rclcpp::Duration print_buf_duration_ = rclcpp::Duration::from_seconds(0);
  std::vector<printMsg_t> print_buf_;

  //std::vector<hardware_interface::CommandInterface> _command_interfaces;
  std::vector<hardware_interface::StateInterface> state_interfaces_;

  std::shared_ptr<orthopus::VESCHost> vesc_host_{nullptr};
  std::shared_ptr<orthopus::VESCTarget> vesc_dev_{nullptr};
  /// Mode applied on activation ("off" if not specified, for backward compatibility).
  std::string default_mode_{"off"};
  /// Max consecutive CAN write failures allowed before write() reports an error.
  unsigned int can_write_failures_threshold_{5};
  /// Hardware component name (from the URDF), used as the log prefix.
  std::string name_;
  /// True when `can_port` starts with 'v' (virtual CAN, simulated board responses).
  bool is_virtual_can_used_ = false;

  /// Unused: ROS entities are created on get_node().
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Service<orthopus_vesc_interfaces::srv::Dev>::SharedPtr dev_srv_;
  rclcpp::Service<orthopus_vesc_interfaces::srv::SetMode>::SharedPtr set_mode_srv_;
  rclcpp::Service<orthopus_vesc_interfaces::srv::Cmd>::SharedPtr cmd_srv_;
  rclcpp::Publisher<orthopus_vesc_interfaces::msg::State>::SharedPtr state_pub_;
  /// Real-time wrapper of `state_pub_`: the publish runs in its own thread, so
  /// publish_joint_state_() can be called from the CAN RX thread.
  std::unique_ptr<realtime_tools::RealtimePublisher<orthopus_vesc_interfaces::msg::State>>
    state_rtpub_;
  rclcpp::Subscription<orthopus_vesc_interfaces::msg::Config>::SharedPtr config_sub_;
};

}  // namespace orthopus_ros
