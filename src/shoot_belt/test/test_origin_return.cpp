#include <gtest/gtest.h>

#include <chrono>
#include <deque>
#include <utility>

#include "shoot_belt/origin_return.hpp"

TEST(OriginReturnWindow, SelectsFirstWindowForPositionInsideIt)
{
  const auto window = shoot_belt::selectOriginReturnWindow(250.0, 1500.0, 0.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 0.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 500.0);
}

TEST(OriginReturnWindow, SelectsNextWindowForPositionInGap)
{
  const auto window = shoot_belt::selectOriginReturnWindow(600.0, 1500.0, 0.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 1500.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 2000.0);
}

TEST(OriginReturnWindow, KeepsPositionAtWindowUpperBoundaryInThatWindow)
{
  const auto window = shoot_belt::selectOriginReturnWindow(2000.0, 1500.0, 0.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 1500.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 2000.0);
}

TEST(OriginReturnWindow, SelectsThirdWindowAfterSecondWindow)
{
  const auto window = shoot_belt::selectOriginReturnWindow(2100.0, 1500.0, 0.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 3000.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 3500.0);
}

TEST(OriginReturnWindow, NegativePositionSelectsFirstWindow)
{
  const auto window = shoot_belt::selectOriginReturnWindow(-100.0, 1500.0, 0.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 0.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 500.0);
}

TEST(OriginReturnWindow, RejectsOverlappingWindowDimensions)
{
  EXPECT_THROW(
    shoot_belt::selectOriginReturnWindow(0.0, 500.0, 0.0, 500.0),
    std::invalid_argument);
}

TEST(OriginReturnWindow, AppliesStartOffsetToFirstWindow)
{
  const auto window = shoot_belt::selectOriginReturnWindow(250.0, 1500.0, 10.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 10.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 500.0);
}

TEST(OriginReturnWindow, SelectsFirstWindowWhenPositionIsBeforeStartOffset)
{
  const auto window = shoot_belt::selectOriginReturnWindow(5.0, 1500.0, 10.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 10.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 500.0);
}

TEST(OriginReturnWindow, AppliesStartOffsetToLaterWindows)
{
  const auto window = shoot_belt::selectOriginReturnWindow(1600.0, 1500.0, 10.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 1510.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 2000.0);
}

TEST(OriginReturnWindow, IncludesStartOffsetBoundary)
{
  const auto window = shoot_belt::selectOriginReturnWindow(1510.0, 1500.0, 10.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 1510.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 2000.0);
}

TEST(OriginReturnWindow, SelectsNextWindowWhenPositionIsInGap)
{
  const auto window = shoot_belt::selectOriginReturnWindow(600.0, 1500.0, 10.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 1510.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 2000.0);
}

TEST(OriginReturnWindow, KeepsUpperBoundaryInCurrentWindow)
{
  const auto window = shoot_belt::selectOriginReturnWindow(2000.0, 1500.0, 10.0, 500.0);
  EXPECT_DOUBLE_EQ(window.lower_mm, 1510.0);
  EXPECT_DOUBLE_EQ(window.upper_mm, 2000.0);
}

TEST(OriginReturnWindow, RejectsStartOffsetAtOrAboveEndOffset)
{
  EXPECT_THROW(
    shoot_belt::selectOriginReturnWindow(100.0, 1500.0, 500.0, 500.0),
    std::invalid_argument);
}

TEST(OriginReturnSlowZone, DetectsFirstAndLaterIntervalsIncludingBoundaries)
{
  constexpr double interval_mm = 1500.0;
  constexpr double zone_width_mm = 200.0;

  EXPECT_TRUE(shoot_belt::isInOriginReturnSlowZone(0.0, interval_mm, zone_width_mm));
  EXPECT_TRUE(shoot_belt::isInOriginReturnSlowZone(200.0, interval_mm, zone_width_mm));
  EXPECT_FALSE(shoot_belt::isInOriginReturnSlowZone(200.001, interval_mm, zone_width_mm));

  EXPECT_TRUE(shoot_belt::isInOriginReturnSlowZone(1500.0, interval_mm, zone_width_mm));
  EXPECT_TRUE(shoot_belt::isInOriginReturnSlowZone(1600.0, interval_mm, zone_width_mm));
  EXPECT_TRUE(shoot_belt::isInOriginReturnSlowZone(1700.0, interval_mm, zone_width_mm));
  EXPECT_FALSE(shoot_belt::isInOriginReturnSlowZone(1700.001, interval_mm, zone_width_mm));
}

TEST(OriginReturnSlowZone, ZeroWidthDisablesSlowZone)
{
  EXPECT_FALSE(shoot_belt::isInOriginReturnSlowZone(100.0, 1500.0, 0.0));
}

TEST(OriginReturnSlowZone, NegativePositionAndInvalidDimensionsAreOutsideZone)
{
  EXPECT_FALSE(shoot_belt::isInOriginReturnSlowZone(-1.0, 1500.0, 200.0));
  EXPECT_FALSE(shoot_belt::isInOriginReturnSlowZone(100.0, 0.0, 200.0));
  EXPECT_FALSE(shoot_belt::isInOriginReturnSlowZone(100.0, 1500.0, 1500.0));
}


TEST(OriginReturnStability, DetectsConstantPositionAfterFullStableWindow)
{
  using Clock = std::chrono::steady_clock;
  std::deque<std::pair<Clock::time_point, double>> samples;
  const auto start = Clock::time_point{};
  double observed_range_mm = -1.0;
  bool stable = false;

  for (int elapsed_ms = 0; elapsed_ms <= 200; elapsed_ms += 10) {
    const auto now = start + std::chrono::milliseconds(elapsed_ms);
    samples.emplace_back(now, -45.7973);
    stable = shoot_belt::hasStablePositionWindow(
      samples, now, std::chrono::milliseconds(100), 3.0, observed_range_mm);
  }

  EXPECT_TRUE(stable);
  EXPECT_NEAR(observed_range_mm, 0.0, 1.0e-9);
  ASSERT_GE(samples.size(), 2U);
  EXPECT_GE(samples.back().first - samples.front().first, std::chrono::milliseconds(100));
}

TEST(OriginReturnStability, RejectsPositionRangeAboveTolerance)
{
  using Clock = std::chrono::steady_clock;
  std::deque<std::pair<Clock::time_point, double>> samples;
  const auto start = Clock::time_point{};
  double observed_range_mm = -1.0;
  bool stable = false;

  for (int elapsed_ms = 0; elapsed_ms <= 200; elapsed_ms += 10) {
    const auto now = start + std::chrono::milliseconds(elapsed_ms);
    samples.emplace_back(now, -2.0 * static_cast<double>(elapsed_ms / 10));
    stable = shoot_belt::hasStablePositionWindow(
      samples, now, std::chrono::milliseconds(100), 3.0, observed_range_mm);
  }

  EXPECT_FALSE(stable);
  EXPECT_GT(observed_range_mm, 3.0);
}

TEST(OriginReturnStability, ExcludesMotionBeforeStablePeriod)
{
  using Clock = std::chrono::steady_clock;
  std::deque<std::pair<Clock::time_point, double>> samples;
  const auto start = Clock::time_point{};
  double observed_range_mm = -1.0;
  bool stable = false;

  for (int elapsed_ms = 0; elapsed_ms <= 200; elapsed_ms += 10) {
    const auto now = start + std::chrono::milliseconds(elapsed_ms);
    const double position_mm =
      elapsed_ms < 100 ? -2.0 * static_cast<double>(elapsed_ms / 10) : -20.0;
    samples.emplace_back(now, position_mm);
    stable = shoot_belt::hasStablePositionWindow(
      samples, now, std::chrono::milliseconds(100), 3.0, observed_range_mm);
  }

  EXPECT_TRUE(stable);
  EXPECT_NEAR(observed_range_mm, 0.0, 1.0e-9);
  ASSERT_GE(samples.size(), 2U);
  EXPECT_GE(samples.front().first, start + std::chrono::milliseconds(100));
}

TEST(OriginReturnStability, ZeroStableTimeRequiresTwoPositionSamples)
{
  using Clock = std::chrono::steady_clock;
  std::deque<std::pair<Clock::time_point, double>> samples;
  const auto start = Clock::time_point{};
  double observed_range_mm = -1.0;

  samples.emplace_back(start, 10.0);
  EXPECT_FALSE(shoot_belt::hasStablePositionWindow(
      samples, start, Clock::duration::zero(), 2.0, observed_range_mm));

  samples.emplace_back(start + std::chrono::milliseconds(1), 11.5);
  EXPECT_TRUE(shoot_belt::hasStablePositionWindow(
      samples, start + std::chrono::milliseconds(1),
      Clock::duration::zero(), 2.0, observed_range_mm));
  EXPECT_DOUBLE_EQ(observed_range_mm, 1.5);
}

TEST(OriginReturnStability, ZeroStableTimeRejectsPositionDifferenceAboveTolerance)
{
  using Clock = std::chrono::steady_clock;
  std::deque<std::pair<Clock::time_point, double>> samples;
  const auto start = Clock::time_point{};
  double observed_range_mm = -1.0;

  samples.emplace_back(start, 10.0);
  samples.emplace_back(start + std::chrono::milliseconds(1), 13.0);
  EXPECT_FALSE(shoot_belt::hasStablePositionWindow(
      samples, start + std::chrono::milliseconds(1),
      Clock::duration::zero(), 2.0, observed_range_mm));
  EXPECT_DOUBLE_EQ(observed_range_mm, 3.0);

  samples.emplace_back(start + std::chrono::milliseconds(2), 14.0);
  EXPECT_TRUE(shoot_belt::hasStablePositionWindow(
      samples, start + std::chrono::milliseconds(2),
      Clock::duration::zero(), 2.0, observed_range_mm));
  EXPECT_DOUBLE_EQ(observed_range_mm, 1.0);
  EXPECT_EQ(samples.size(), 2U);
}

TEST(OriginReturnCurrentDetection, DetectsPositiveAndNegativeCurrent)
{
  using Clock = std::chrono::steady_clock;
  shoot_belt::CurrentThresholdDetector<Clock::time_point, Clock::duration> detector;
  const auto start = Clock::time_point{};

  EXPECT_FALSE(detector.update(start, 7.0, 7.0, std::chrono::milliseconds(100)));
  EXPECT_FALSE(detector.update(
      start + std::chrono::milliseconds(50), -8.0, 7.0,
      std::chrono::milliseconds(100)));
  EXPECT_TRUE(detector.update(
      start + std::chrono::milliseconds(100), 9.0, 7.0,
      std::chrono::milliseconds(100)));
}

TEST(OriginReturnCurrentDetection, ResetsWhenCurrentDropsBelowThreshold)
{
  using Clock = std::chrono::steady_clock;
  shoot_belt::CurrentThresholdDetector<Clock::time_point, Clock::duration> detector;
  const auto start = Clock::time_point{};

  EXPECT_FALSE(detector.update(start, 8.0, 7.0, std::chrono::milliseconds(100)));
  EXPECT_FALSE(detector.update(
      start + std::chrono::milliseconds(50), 6.9, 7.0,
      std::chrono::milliseconds(100)));
  EXPECT_FALSE(detector.update(
      start + std::chrono::milliseconds(100), -8.0, 7.0,
      std::chrono::milliseconds(100)));
  EXPECT_TRUE(detector.update(
      start + std::chrono::milliseconds(200), -7.5, 7.0,
      std::chrono::milliseconds(100)));
}

TEST(OriginReturnCurrentDetection, TriggersOnFirstQualifyingSampleWhenStableTimeIsZero)
{
  using Clock = std::chrono::steady_clock;
  shoot_belt::CurrentThresholdDetector<Clock::time_point, Clock::duration> detector;
  const auto start = Clock::time_point{};

  EXPECT_TRUE(detector.update(start, 7.0, 7.0, Clock::duration::zero()));
}

TEST(OriginReturnCurrentDetection, ZeroStableTimeStillRequiresThreshold)
{
  using Clock = std::chrono::steady_clock;
  shoot_belt::CurrentThresholdDetector<Clock::time_point, Clock::duration> detector;
  const auto start = Clock::time_point{};

  EXPECT_FALSE(detector.update(start, 6.9, 7.0, Clock::duration::zero()));
  EXPECT_TRUE(detector.update(
      start + std::chrono::milliseconds(1), -7.0, 7.0, Clock::duration::zero()));
}

TEST(OriginReturnCurrentDetection, DoesNotCountDuplicateSamples)
{
  using Clock = std::chrono::steady_clock;
  shoot_belt::CurrentThresholdDetector<Clock::time_point, Clock::duration> detector;
  const auto start = Clock::time_point{};

  EXPECT_FALSE(detector.update(start, 8.0, 7.0, std::chrono::milliseconds(100)));
  EXPECT_FALSE(detector.update(start, 8.0, 7.0, std::chrono::milliseconds(100)));
  EXPECT_TRUE(detector.update(
      start + std::chrono::milliseconds(100), 8.0, 7.0,
      std::chrono::milliseconds(100)));
}

TEST(OriginReturnCombinedDetection, RequiresBothPositionAndCurrentConditions)
{
  using Clock = std::chrono::steady_clock;
  using Duration = std::chrono::duration<double>;
  shoot_belt::PositionAndCurrentDetector<Clock::time_point, Duration> detector;
  const auto start = Clock::time_point{};

  EXPECT_FALSE(detector.updateCurrent(start, 8.0, 7.0, Duration::zero()));
  EXPECT_FALSE(detector.updatePosition(start, 10.0, Duration::zero(), 1.0));
  EXPECT_TRUE(detector.updatePosition(
      start + std::chrono::milliseconds(10), 10.5, Duration::zero(), 1.0));
  EXPECT_TRUE(detector.isDetected());
}

TEST(OriginReturnCombinedDetection, CurrentDropBelowThresholdClearsCombinedCondition)
{
  using Clock = std::chrono::steady_clock;
  using Duration = std::chrono::duration<double>;
  shoot_belt::PositionAndCurrentDetector<Clock::time_point, Duration> detector;
  const auto start = Clock::time_point{};

  EXPECT_FALSE(detector.updatePosition(start, 10.0, Duration::zero(), 1.0));
  EXPECT_FALSE(detector.updateCurrent(start, 8.0, 7.0, Duration::zero()));
  EXPECT_TRUE(detector.updatePosition(
      start + std::chrono::milliseconds(10), 10.5, Duration::zero(), 1.0));
  EXPECT_FALSE(detector.updateCurrent(
      start + std::chrono::milliseconds(20), 6.9, 7.0, Duration::zero()));
  EXPECT_FALSE(detector.isDetected());
}

TEST(OriginReturnCombinedDetection, PositionMovementClearsCombinedCondition)
{
  using Clock = std::chrono::steady_clock;
  using Duration = std::chrono::duration<double>;
  shoot_belt::PositionAndCurrentDetector<Clock::time_point, Duration> detector;
  const auto start = Clock::time_point{};

  EXPECT_FALSE(detector.updatePosition(start, 10.0, Duration::zero(), 1.0));
  EXPECT_FALSE(detector.updateCurrent(start, 8.0, 7.0, Duration::zero()));
  EXPECT_TRUE(detector.updatePosition(
      start + std::chrono::milliseconds(10), 10.5, Duration::zero(), 1.0));
  EXPECT_FALSE(detector.updatePosition(
      start + std::chrono::milliseconds(20), 13.0, Duration::zero(), 1.0));
  EXPECT_FALSE(detector.isDetected());
}
