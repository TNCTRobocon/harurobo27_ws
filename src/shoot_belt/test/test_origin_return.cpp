#include <gtest/gtest.h>

#include "shoot_belt/origin_return.hpp"

TEST(OriginReturnWindow, SelectsFirstWindowForPositionInsideIt)
{
  const auto window = shoot_belt::selectOriginReturnWindow(250.0, 1500.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 0.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 500.0);
}

TEST(OriginReturnWindow, SelectsNextWindowForPositionInGap)
{
  const auto window = shoot_belt::selectOriginReturnWindow(600.0, 1500.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 1500.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 2000.0);
}

TEST(OriginReturnWindow, KeepsPositionAtWindowUpperBoundaryInThatWindow)
{
  const auto window = shoot_belt::selectOriginReturnWindow(2000.0, 1500.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 1500.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 2000.0);
}

TEST(OriginReturnWindow, SelectsThirdWindowAfterSecondWindow)
{
  const auto window = shoot_belt::selectOriginReturnWindow(2100.0, 1500.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 3000.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 3500.0);
}

TEST(OriginReturnWindow, NegativePositionSelectsFirstWindow)
{
  const auto window = shoot_belt::selectOriginReturnWindow(-100.0, 1500.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 0.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 500.0);
}

TEST(OriginReturnWindow, RejectsOverlappingWindowDimensions)
{
  EXPECT_THROW(
    shoot_belt::selectOriginReturnWindow(0.0, 500.0, 500.0),
    std::invalid_argument);
}
