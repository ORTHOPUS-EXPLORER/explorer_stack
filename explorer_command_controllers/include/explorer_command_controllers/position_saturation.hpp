#ifndef EXPLORER_COMMAND_CONTROLLERS__POSITION_SATURATION_HPP_
#define EXPLORER_COMMAND_CONTROLLERS__POSITION_SATURATION_HPP_

#include <cstddef>
#include <optional>
#include <vector>

namespace explorer_command_controllers
{
/// @brief Saturation settings, shared by all joints.
struct PositionSaturationConfig
{
  /// Clamp the command to [measured - threshold, measured + threshold]
  bool enable = true;
  /// Maximum allowed distance between command and measured position (rad), must be >= 0
  double threshold = 0.0;
  /// What happens when a joint pushed further than the threshold is released:
  /// - false: it springs back to the reference
  /// - true: it springs back by about the threshold, then stays there
  bool persistent = false;
};

/**
 * @brief Keeps the command of each joint close to its measured position. Independent of ROS.
 *
 * In persistent mode, the source of the reference doesn't know that the joint was pushed and keeps
 * sending the original position. The shift caused by the clamping is therefore stored as an offset,
 * one per joint, and added to every following reference.
 *
 * Example with a threshold of 0.2, a reference of 0.5 and a joint held at 0.0: the command is
 * clamped to 0.2 and the offset becomes -0.3. Once released, the joint settles at 0.2.
 * If the reference then moves to 0.51, the command becomes 0.21.
 */
class PositionSaturation
{
public:
  /**
   * @brief Create the saturation, with all offsets at 0.
   * @param joint_count Number of joints.
   * @param config Saturation settings.
   * @throws std::invalid_argument if `config.threshold` < 0.
   */
  PositionSaturation(std::size_t joint_count, const PositionSaturationConfig& config);

  /**
   * @brief Change the settings.
   *
   * Offsets are kept, even if saturation or persistence is disabled.
   *
   * @param config New saturation settings.
   * @throws std::invalid_argument if `config.threshold` < 0. The previous settings are kept.
   */
  void set_config(const PositionSaturationConfig& config);

  /// @brief Clear all offsets: the next commands follow the reference again.
  void reset();

  /**
   * @brief [real-time safe] Compute the command of one joint.
   *
   * Call it once per joint at each cycle. In persistent mode, also updates the offset of the joint.
   *
   * @param joint Index of the joint, must be < `joint_count`.
   * @param reference Requested position (rad). NaN or infinite gives a NaN command.
   * @param measured Measured position (rad). When missing, NaN or infinite, the command isn't
   *        saturated.
   * @return reference + offset, clamped around the measured position when saturation is enabled.
   */
  [[nodiscard]] double compute(std::size_t joint, double reference, std::optional<double> measured);

private:
  PositionSaturationConfig config_;
  std::vector<double> offsets_;
};

}  // namespace explorer_command_controllers

#endif  // EXPLORER_COMMAND_CONTROLLERS__POSITION_SATURATION_HPP_
