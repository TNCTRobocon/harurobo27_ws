#ifndef SHOOT_BELT__OPERATION_STATE_HPP_
#define SHOOT_BELT__OPERATION_STATE_HPP_

#include <cstdint>

namespace shoot_belt
{

// A successfully initialized idle controller holds the 0 mm origin in position mode.
constexpr std::uint8_t kPositionControlMode = 2U;
constexpr std::uint8_t kReadyControlMode = kPositionControlMode;

enum class OperationState : std::uint8_t
{
  ERROR = 0U,
  RUNNING = 1U,
  READY = 2U,
  CANCELLED = 3U,
  RESETTING = 4U,
  RESET_FAILED = 5U,
  RESET_REQUIRED = 6U
};

constexpr bool canAcceptAction(OperationState state) noexcept
{
  return state == OperationState::READY;
}

constexpr bool canStartOriginReset(OperationState state) noexcept
{
  return state == OperationState::RESET_REQUIRED ||
         state == OperationState::CANCELLED ||
         state == OperationState::ERROR ||
         state == OperationState::RESET_FAILED;
}

constexpr OperationState actionTerminalState(
  bool emergency_or_feedback_fault,
  bool stopped_or_cancelled,
  bool succeeded) noexcept
{
  if (emergency_or_feedback_fault) {
    return OperationState::ERROR;
  }
  if (stopped_or_cancelled) {
    return OperationState::CANCELLED;
  }
  return succeeded ? OperationState::READY : OperationState::ERROR;
}

}  // namespace shoot_belt

#endif  // SHOOT_BELT__OPERATION_STATE_HPP_
