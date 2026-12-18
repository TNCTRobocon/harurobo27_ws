#include <gtest/gtest.h>

#include "dice_roller/axis_direction.hpp"

TEST(AxisDirection, AcceptsOnlyPositiveOrNegativeOne)
{
  EXPECT_TRUE(dice_roller::is_valid_axis_direction_sign(1));
  EXPECT_TRUE(dice_roller::is_valid_axis_direction_sign(-1));
  EXPECT_FALSE(dice_roller::is_valid_axis_direction_sign(0));
  EXPECT_FALSE(dice_roller::is_valid_axis_direction_sign(2));
}

TEST(AxisDirection, PositiveSignPreservesRawCoordinates)
{
  EXPECT_FLOAT_EQ(dice_roller::raw_axis_to_logical(12.5F, 1), 12.5F);
  EXPECT_FLOAT_EQ(dice_roller::logical_axis_to_raw(-30.0F, 1), -30.0F);
}

TEST(AxisDirection, NegativeSignReversesRawAndLogicalCoordinates)
{
  EXPECT_FLOAT_EQ(dice_roller::raw_axis_to_logical(12.5F, -1), -12.5F);
  EXPECT_FLOAT_EQ(dice_roller::logical_axis_to_raw(-30.0F, -1), 30.0F);
}

TEST(AxisDirection, NegativeSignReversesRelativeMotionFromStartupOrigin)
{
  constexpr int direction_sign = -1;
  constexpr float raw_startup_position = 20.0F;
  constexpr float logical_startup_position =
    dice_roller::raw_axis_to_logical(raw_startup_position, direction_sign);
  constexpr float logical_offset = 100.0F;
  constexpr float logical_target = logical_startup_position + logical_offset;
  constexpr float raw_target = dice_roller::logical_axis_to_raw(
    logical_target, direction_sign);

  EXPECT_FLOAT_EQ(logical_startup_position, -20.0F);
  EXPECT_FLOAT_EQ(logical_target, 80.0F);
  EXPECT_FLOAT_EQ(raw_target, -80.0F);
  EXPECT_FLOAT_EQ(raw_target - raw_startup_position, -100.0F);
}

TEST(AxisDirection, ArrivalToleranceIsSymmetricAroundPositiveOrNegativeTargets)
{
  constexpr double tolerance = 3.0;
  EXPECT_TRUE(dice_roller::is_within_axis_tolerance(-98.0, -100.0, tolerance));
  EXPECT_TRUE(dice_roller::is_within_axis_tolerance(-103.0, -100.0, tolerance));
  EXPECT_FALSE(dice_roller::is_within_axis_tolerance(-104.0, -100.0, tolerance));
  EXPECT_TRUE(dice_roller::is_within_axis_tolerance(98.0, 100.0, tolerance));
  EXPECT_TRUE(dice_roller::is_within_axis_tolerance(103.0, 100.0, tolerance));
  EXPECT_FALSE(dice_roller::is_within_axis_tolerance(104.0, 100.0, tolerance));
}

TEST(AxisDirection, RejectsNegativeTolerance)
{
  EXPECT_FALSE(dice_roller::is_within_axis_tolerance(10.0, 10.0, -1.0));
}
