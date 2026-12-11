#include <gtest/gtest.h>

#include <stdexcept>

#include "shoot_belt/command_ramp.hpp"

TEST(CommandRamp, IncreasesAtConfiguredRate)
{
  EXPECT_DOUBLE_EQ(shoot_belt::rampTowards(5.0, 40.0, 20.0, 0.01), 5.2);
}

TEST(CommandRamp, DecreasesAtConfiguredRate)
{
  EXPECT_DOUBLE_EQ(shoot_belt::rampTowards(30.0, 0.0, 30.0, 0.01), 29.7);
}

TEST(CommandRamp, ReachesTargetWithoutOvershoot)
{
  EXPECT_DOUBLE_EQ(shoot_belt::rampTowards(39.9, 40.0, 20.0, 0.01), 40.0);
  EXPECT_DOUBLE_EQ(shoot_belt::rampTowards(-39.9, -40.0, 20.0, 0.01), -40.0);
}

TEST(CommandRamp, SupportsSmoothDirectionReversalThroughZero)
{
  const double halfway = shoot_belt::rampTowards(30.0, -30.0, 30.0, 1.0);
  EXPECT_DOUBLE_EQ(halfway, 0.0);
  EXPECT_DOUBLE_EQ(shoot_belt::rampTowards(0.0, -30.0, 30.0, 0.5), -15.0);
}

TEST(CommandRamp, ZeroElapsedTimeDoesNotChangeCommand)
{
  EXPECT_DOUBLE_EQ(shoot_belt::rampTowards(5.0, 40.0, 20.0, 0.0), 5.0);
}

TEST(CommandRamp, RejectsInvalidInputs)
{
  EXPECT_THROW(shoot_belt::rampTowards(0.0, 1.0, 0.0, 0.01), std::invalid_argument);
  EXPECT_THROW(shoot_belt::rampTowards(0.0, 1.0, 1.0, -0.01), std::invalid_argument);
}
