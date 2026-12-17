#include <array>
#include <gtest/gtest.h>

#include "dice_roller/rotation_table.hpp"

TEST(RotationTable, ContainsAllTwentyFourSpecifiedPairs)
{
  EXPECT_EQ(dice_roller::rotation_table().size(), 24U);
}

TEST(RotationTable, EverySpecifiedPairHasTheExpectedPlan)
{
  struct Expected
  {
    uint8_t right;
    uint8_t left;
    float angle;
    dice_roller::ExtraOperation operation;
  };

  const std::array<Expected, 24> expected{{
    {1U, 2U,  90.0F, dice_roller::ExtraOperation::FRONT},
    {1U, 3U,  90.0F, dice_roller::ExtraOperation::FRONT},
    {1U, 4U,  90.0F, dice_roller::ExtraOperation::FRONT},
    {1U, 5U,  90.0F, dice_roller::ExtraOperation::FRONT},
    {2U, 1U, -90.0F, dice_roller::ExtraOperation::FRONT},
    {2U, 3U,   0.0F, dice_roller::ExtraOperation::NONE},
    {2U, 4U, 180.0F, dice_roller::ExtraOperation::NONE},
    {2U, 6U,  90.0F, dice_roller::ExtraOperation::BACK},
    {3U, 1U, -90.0F, dice_roller::ExtraOperation::FRONT},
    {3U, 2U, 180.0F, dice_roller::ExtraOperation::NONE},
    {3U, 5U,   0.0F, dice_roller::ExtraOperation::NONE},
    {3U, 6U,  90.0F, dice_roller::ExtraOperation::BACK},
    {4U, 1U, -90.0F, dice_roller::ExtraOperation::FRONT},
    {4U, 2U,   0.0F, dice_roller::ExtraOperation::NONE},
    {4U, 5U, 180.0F, dice_roller::ExtraOperation::NONE},
    {4U, 6U,  90.0F, dice_roller::ExtraOperation::BACK},
    {5U, 1U, -90.0F, dice_roller::ExtraOperation::FRONT},
    {5U, 3U, 180.0F, dice_roller::ExtraOperation::NONE},
    {5U, 4U,   0.0F, dice_roller::ExtraOperation::NONE},
    {5U, 6U,  90.0F, dice_roller::ExtraOperation::BACK},
    {6U, 2U, -90.0F, dice_roller::ExtraOperation::BACK},
    {6U, 3U, -90.0F, dice_roller::ExtraOperation::BACK},
    {6U, 4U, -90.0F, dice_roller::ExtraOperation::BACK},
    {6U, 5U, -90.0F, dice_roller::ExtraOperation::BACK},
  }};

  for (const auto & item : expected) {
    const auto actual = dice_roller::find_rotation_plan(item.right, item.left);
    ASSERT_TRUE(actual.has_value()) << "right=" << static_cast<int>(item.right)
                                    << " left=" << static_cast<int>(item.left);
    EXPECT_FLOAT_EQ(actual->angle_delta_deg, item.angle);
    EXPECT_EQ(actual->extra_operation, item.operation);
  }
}

TEST(RotationTable, RejectsUnlistedPairs)
{
  EXPECT_FALSE(dice_roller::find_rotation_plan(1U, 1U).has_value());
  EXPECT_FALSE(dice_roller::find_rotation_plan(2U, 5U).has_value());
  EXPECT_FALSE(dice_roller::find_rotation_plan(6U, 1U).has_value());
}
