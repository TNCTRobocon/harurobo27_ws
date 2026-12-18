#pragma once

#include <cstdint>

namespace dice_roller
{

// TX command values for CAN ID 0x1A2.
constexpr uint8_t kGripperOpenCommand = 0U;
constexpr uint8_t kGripperCloseCommand = 3U;

// RX state values for CAN ID 0x2A2.
constexpr uint8_t kGripperOpenFeedback = 0U;
constexpr uint8_t kGripperClosedFeedback = 1U;
constexpr uint8_t kGripperMovingFeedback = 2U;

constexpr bool is_valid_gripper_command(const uint8_t command) noexcept
{
  return command == kGripperOpenCommand || command == kGripperCloseCommand;
}

constexpr bool is_valid_gripper_feedback_state(const uint8_t state) noexcept
{
  return state <= kGripperMovingFeedback;
}

// The action tracker stores the expected RX state; convert it to the distinct TX value.
constexpr bool gripper_command_for_feedback_target(
  const uint8_t feedback_target, uint8_t & command) noexcept
{
  if (feedback_target == kGripperOpenFeedback) {
    command = kGripperOpenCommand;
    return true;
  }
  if (feedback_target == kGripperClosedFeedback) {
    command = kGripperCloseCommand;
    return true;
  }
  return false;
}

}  // namespace dice_roller
