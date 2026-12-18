#include <cstdint>

#include <gtest/gtest.h>

#include "dice_roller/gripper_protocol.hpp"

TEST(GripperProtocol, MapsOpenFeedbackTargetToOpenCommand)
{
  uint8_t command = 0xFFU;
  ASSERT_TRUE(dice_roller::gripper_command_for_feedback_target(
      dice_roller::kGripperOpenFeedback, command));
  EXPECT_EQ(command, 0U);
}

TEST(GripperProtocol, MapsClosedFeedbackTargetToCommandThree)
{
  uint8_t command = 0xFFU;
  ASSERT_TRUE(dice_roller::gripper_command_for_feedback_target(
      dice_roller::kGripperClosedFeedback, command));
  EXPECT_EQ(command, 3U);
}

TEST(GripperProtocol, DoesNotUseMovingStateAsCommandTarget)
{
  uint8_t command = 0xFFU;
  EXPECT_FALSE(dice_roller::gripper_command_for_feedback_target(
      dice_roller::kGripperMovingFeedback, command));
}

TEST(GripperProtocol, AcceptsOnlyOpenAndCloseCommandValues)
{
  EXPECT_TRUE(dice_roller::is_valid_gripper_command(0U));
  EXPECT_TRUE(dice_roller::is_valid_gripper_command(3U));
  EXPECT_FALSE(dice_roller::is_valid_gripper_command(1U));
  EXPECT_FALSE(dice_roller::is_valid_gripper_command(2U));
}

TEST(GripperProtocol, KeepsFeedbackStatesAtZeroOneAndTwo)
{
  EXPECT_TRUE(dice_roller::is_valid_gripper_feedback_state(0U));
  EXPECT_TRUE(dice_roller::is_valid_gripper_feedback_state(1U));
  EXPECT_TRUE(dice_roller::is_valid_gripper_feedback_state(2U));
  EXPECT_FALSE(dice_roller::is_valid_gripper_feedback_state(3U));
}
