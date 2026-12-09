#ifndef EXPLORER_INPUT_DEVICES_BUTTON_HANDLER_H
#define EXPLORER_INPUT_DEVICES_BUTTON_HANDLER_H

#include <chrono>
#include <functional>
#include <string>

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono;

/// @file
/// @brief Receives physical button interactions (clicks)

namespace input_device
{
/// Default press duration (ms), separates a short click from a long click
constexpr auto button_default_threshold_ms = 500;

/**
 * @brief Detects short and long clicks of a button from its sampled state.
 *
 * Each click is reported once: reading it with is_short_click() / is_long_click() clears it.
 */
class ButtonHandler
{
public:
  ButtonHandler() = default;

  /**
    * @brief 
    * 
    * @param threshold_ms Press duration (ms) separating a short click from a long click
    */
  void init(int threshold_ms);

  /**
    * @brief 
    * 
    * @param button_actual Current button state (true when pressed), at each new sample
    */
  void update(bool button_actual);

  /**
    * @brief Indicates if button is currently pushed as short click
    * 
    * @return true once per short click since the last call
    */
  bool is_short_click();

  /**
    * @brief Indicates if button is currently pushed as a long click
    * 
    * @return true once per long click since the last call
    */
  bool is_long_click();

private:
  int threshold_ms_ = button_default_threshold_ms;
  mutable std::mutex mutex_click_;
  bool short_click_ RCPPUTILS_TSA_GUARDED_BY(mutex_click_) = false;
  bool long_click_ RCPPUTILS_TSA_GUARDED_BY(mutex_click_) = false;
  bool long_click_sent_ RCPPUTILS_TSA_GUARDED_BY(mutex_click_) = false;
  bool button_prev_ = false;
  std::chrono::steady_clock::time_point start_;
};

}  // namespace input_device

#endif