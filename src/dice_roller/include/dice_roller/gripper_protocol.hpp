#pragma once

#include <cstdint>

namespace dice_roller
{

// TX command values for CAN ID 0x1A2.
constexpr uint8_t kGripperOpenCommand = 0U;
constexpr uint8_t kGripperCloseCommand = 3U;

// RX state values for CAN ID 0x2A2. These are independent of TX command values.
constexpr uint8_t kGripperOpenFeedback = 0U;
constexpr uint8_t kGripperClosedFeedback = 1U;
constexpr uint8_t kGripperMovingFeedback = 2U;

constexpr bool is_valid_gripper_close_command(const uint8_t command) noexcept
{
  return command == 1U || command == kGripperCloseCommand;
}

constexpr bool is_valid_gripper_command(
  const uint8_t command, const uint8_t close_command) noexcept
{
  return is_valid_gripper_close_command(close_command) &&
         (command == kGripperOpenCommand || command == close_command);
}

// Preserve the original default-command helper for existing callers.
constexpr bool is_valid_gripper_command(const uint8_t command) noexcept
{
  return is_valid_gripper_command(command, kGripperCloseCommand);
}

constexpr bool is_valid_gripper_feedback_state(const uint8_t state) noexcept
{
  return state <= kGripperMovingFeedback;
}

// Convert the expected RX state to the configured TX command value.
constexpr bool gripper_command_for_feedback_target(
  const uint8_t feedback_target,
  const uint8_t close_command,
  uint8_t & command) noexcept
{
  if (feedback_target == kGripperOpenFeedback) {
    command = kGripperOpenCommand;
    return true;
  }
  if (feedback_target == kGripperClosedFeedback &&
    is_valid_gripper_close_command(close_command))
  {
    command = close_command;
    return true;
  }
  return false;
}

// Preserve the original default mapping for existing callers.
constexpr bool gripper_command_for_feedback_target(
  const uint8_t feedback_target, uint8_t & command) noexcept
{
  return gripper_command_for_feedback_target(
    feedback_target, kGripperCloseCommand, command);
}

}  // namespace dice_roller
