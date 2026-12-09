#ifndef EXPLORER_USER_INTERFACES_CPP_TRAJECTORY_MANAGER_H
#define EXPLORER_USER_INTERFACES_CPP_TRAJECTORY_MANAGER_H

#include <chrono>
#include <functional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "yaml-cpp/yaml.h"

using namespace std::chrono;

/// @file
/// @brief Provides struct(s), enum(s) and class(es) regarding trajectory management

namespace space_control
{

/// Represents a joint limit
struct JointLimit
{
  bool enabled;
  double min;
  double max;
};

/// Indicates arm position according to deploy trajectory
enum class RetractStatus
{
  RETRACTED,
  IN_PROGRESS,
  READY
};

// Convert RetractStatus to string
std::string to_string(RetractStatus status);

/**
  * \brief Moves the arm along the deploy trajectory (waypoints of the trajectory file), driven by
  * a single axis.
  *
  * A positive axis value deploys (toward READY), a negative one retracts (toward RETRACTED), its
  * magnitude sets the speed of the joint moving the most (rad/s). Releasing the axis holds the
  * current position. Retracting from READY first rejoins READY, as the arm may have been moved in
  * Cartesian since.
  *
  * Call update() then get_trajectory() at each cycle, and send the trajectory to the
  * joint_trajectory_controller. When no trajectory is loaded, it is disabled and reports READY.
  */
class TrajectoryManager
{
public:
  TrajectoryManager() = default;

  /// Load and validate the trajectory file.
  /// Trajectory control is enabled only when this succeeds
  bool load_trajectory(const std::string& filename);

  /// Report trajectory control "readyness".
  bool is_enabled() const;

  void update(std::array<double, 7> q_current, float axe_value);

  std::optional<trajectory_msgs::msg::JointTrajectory> get_trajectory();

  void reset();

  /// Get current RetractStatus
  RetractStatus get_status() const;

private:
  bool enabled_ = false;

  std::vector<JointLimit> joint_limits_;

  YAML::Node traj;

  /// Deploy trajectory waypoints (joints 1 to 6, rad) from the trajectory file:
  /// first one is RETRACTED, last one is READY
  std::vector<std::array<double, 6>> init_points_;
  /// Waypoint currently targeted in init_points_, moves by one when reached or on direction change
  std::size_t current_point_index_ = 0;

  /// Positions of J1 -> J6 (gripper excluded)
  std::array<double, 6> q_current_;
  /// Position to hold when joystick is released
  std::array<double, 6> q_hold_ = {
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  };
  /// Track if q_hold_ has been initialized with actual position
  bool q_hold_initialized_ = false;
  double gripper_;
  float axe_value_ = 0.0;
  float axe_value_prev_ = axe_value_;
  /// Sign of the last non-zero input (0 = none yet), a direction change is a sign change of it
  int last_direction_ = 0;
  bool new_direction_ = false;

  double traj_end_time_ = 0.0;

  bool trajectory_completed_ = false;
  RetractStatus status_ = RetractStatus::RETRACTED;

  static bool are_point_almost_equal_(
    const std::array<double, 6>& p1, const std::array<double, 6>& p2,
    double epsilon = 3.5e-2);  //2° tolerance

  bool validate_trajectory_() const;

  void update_status_();
};

}  // namespace space_control

#endif
