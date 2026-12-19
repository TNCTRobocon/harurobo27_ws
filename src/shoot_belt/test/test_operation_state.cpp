#include <gtest/gtest.h>

#include "shoot_belt/operation_state.hpp"

TEST(OperationState, NumericValuesRemainStable)
{
  using shoot_belt::OperationState;
  EXPECT_EQ(static_cast<std::uint8_t>(OperationState::ERROR), 0U);
  EXPECT_EQ(static_cast<std::uint8_t>(OperationState::RUNNING), 1U);
  EXPECT_EQ(static_cast<std::uint8_t>(OperationState::READY), 2U);
  EXPECT_EQ(static_cast<std::uint8_t>(OperationState::CANCELLED), 3U);
  EXPECT_EQ(static_cast<std::uint8_t>(OperationState::RESETTING), 4U);
  EXPECT_EQ(static_cast<std::uint8_t>(OperationState::RESET_FAILED), 5U);
  EXPECT_EQ(static_cast<std::uint8_t>(OperationState::RESET_REQUIRED), 6U);
}

TEST(OperationState, ReadyControlModeHoldsZeroPosition)
{
  EXPECT_EQ(shoot_belt::kPositionControlMode, 2U);
  EXPECT_EQ(shoot_belt::kReadyControlMode, 2U);
}

TEST(OperationState, OnlyReadyAcceptsAction)
{
  using shoot_belt::OperationState;
  EXPECT_TRUE(shoot_belt::canAcceptAction(OperationState::READY));

  EXPECT_FALSE(shoot_belt::canAcceptAction(OperationState::ERROR));
  EXPECT_FALSE(shoot_belt::canAcceptAction(OperationState::RUNNING));
  EXPECT_FALSE(shoot_belt::canAcceptAction(OperationState::CANCELLED));
  EXPECT_FALSE(shoot_belt::canAcceptAction(OperationState::RESETTING));
  EXPECT_FALSE(shoot_belt::canAcceptAction(OperationState::RESET_FAILED));
  EXPECT_FALSE(shoot_belt::canAcceptAction(OperationState::RESET_REQUIRED));
}

TEST(OperationState, ResetIsAllowedOnlyFromRecoverableStates)
{
  using shoot_belt::OperationState;
  EXPECT_TRUE(shoot_belt::canStartOriginReset(OperationState::RESET_REQUIRED));
  EXPECT_TRUE(shoot_belt::canStartOriginReset(OperationState::CANCELLED));
  EXPECT_TRUE(shoot_belt::canStartOriginReset(OperationState::ERROR));
  EXPECT_TRUE(shoot_belt::canStartOriginReset(OperationState::RESET_FAILED));

  EXPECT_FALSE(shoot_belt::canStartOriginReset(OperationState::RUNNING));
  EXPECT_FALSE(shoot_belt::canStartOriginReset(OperationState::READY));
  EXPECT_FALSE(shoot_belt::canStartOriginReset(OperationState::RESETTING));
}

TEST(OperationState, ActionTerminalStatePrioritizesSafetyFaults)
{
  using shoot_belt::OperationState;
  EXPECT_EQ(
    shoot_belt::actionTerminalState(true, true, true),
    OperationState::ERROR);
  EXPECT_EQ(
    shoot_belt::actionTerminalState(false, true, true),
    OperationState::CANCELLED);
  EXPECT_EQ(
    shoot_belt::actionTerminalState(false, false, true),
    OperationState::READY);
  EXPECT_EQ(
    shoot_belt::actionTerminalState(false, false, false),
    OperationState::ERROR);
}
