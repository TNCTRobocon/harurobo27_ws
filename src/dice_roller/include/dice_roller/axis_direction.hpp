#pragma once

#include <cmath>

namespace dice_roller
{

inline constexpr bool is_valid_axis_direction_sign(const int sign) noexcept
{
  return sign == 1 || sign == -1;
}

// Convert raw STM32/CAN coordinates to the logical coordinates used by the controller.
inline constexpr float raw_axis_to_logical(const float raw_value, const int direction_sign) noexcept
{
  return static_cast<float>(direction_sign) * raw_value;
}

// Convert a logical target back to the raw STM32/CAN coordinate system.
inline constexpr float logical_axis_to_raw(const float logical_value, const int direction_sign) noexcept
{
  // For direction_sign in {+1, -1}, the inverse is the same multiplication.
  return static_cast<float>(direction_sign) * logical_value;
}

// The tolerance is a non-negative magnitude and is symmetric around the target.
inline bool is_within_axis_tolerance(
  const double feedback, const double target, const double tolerance) noexcept
{
  return tolerance >= 0.0 && std::abs(feedback - target) <= tolerance;
}

}  // namespace dice_roller
