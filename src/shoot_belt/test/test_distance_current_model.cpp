#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

#include "shoot_belt/distance_current_model.hpp"

namespace
{

class TemporaryCsv
{
public:
  explicit TemporaryCsv(const std::string & contents)
  {
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
      ("shoot_belt_distance_model_" + std::to_string(stamp) + ".csv");
    std::ofstream output(path_);
    output << contents;
  }

  ~TemporaryCsv()
  {
    std::error_code error;
    std::filesystem::remove(path_, error);
  }

  std::string path() const {return path_.string();}

private:
  std::filesystem::path path_;
};

const shoot_belt::DistanceCalibrationEntry & entryAt(
  const shoot_belt::DistanceCurrentModel & model, std::size_t index)
{
  return model.entries().at(index);
}

}  // namespace

TEST(DistanceCurrentModel, RemovesMedianOutliersAndStopsAtNonMonotonicCurrent)
{
  TemporaryCsv csv(
    "timestamp,command_current_a,distance_m\n"
    "\"2026-12-13 12:00:00.000\",9.0,9.0\n"
    "\"2026-12-14 12:00:00.000\",10.0,1.00\n"
    "\"2026-12-14 12:01:00.000\",10.0,1.02\n"
    "\"2026-12-14 12:02:00.000\",10.0,1.04\n"
    "\"2026-12-14 12:03:00.000\",10.0,2.00\n"
    "\"2026-12-14 12:04:00.000\",11.0,1.48\n"
    "\"2026-12-14 12:05:00.000\",11.0,1.50\n"
    "\"2026-12-14 12:06:00.000\",11.0,1.52\n"
    "\"2026-12-14 12:07:00.000\",12.0,1.39\n"
    "\"2026-12-14 12:08:00.000\",12.0,1.40\n"
    "\"2026-12-14 12:09:00.000\",12.0,1.41\n"
    "\"2026-12-14 12:10:00.000\",13.0,1.80\n"
    "\"2026-12-14 12:11:00.000\",13.0,1.81\n"
    "\"2026-12-14 12:12:00.000\",13.0,1.82\n"
    "\"2026-12-14 12:13:00.000\",14.0,1.90\n"
    "\"2026-12-14 12:14:00.000\",14.0,1.91\n");

  shoot_belt::DistanceCurrentModel model;
  std::string error;
  ASSERT_TRUE(model.load(csv.path(), "2026-12-14", 0.30, 3, "linear", false, error)) << error;

  ASSERT_EQ(model.entries().size(), 5U);
  EXPECT_EQ(model.dateRecordCount(), 15U);
  EXPECT_EQ(model.validMeasurementCount(), 15U);

  EXPECT_EQ(entryAt(model, 0).sample_count, 3U);
  EXPECT_EQ(entryAt(model, 0).excluded_outlier_count, 1U);
  EXPECT_DOUBLE_EQ(entryAt(model, 0).mean_distance_m, 1.02);
  EXPECT_EQ(entryAt(model, 0).status, "USED");

  EXPECT_EQ(entryAt(model, 2).status, "NON_MONOTONIC");
  EXPECT_EQ(entryAt(model, 3).status, "OUTSIDE_INTERVAL");
  EXPECT_EQ(entryAt(model, 4).status, "LOW_SAMPLES");

  EXPECT_DOUBLE_EQ(model.minCurrentA(), 10.0);
  EXPECT_DOUBLE_EQ(model.maxCurrentA(), 11.0);
  EXPECT_DOUBLE_EQ(model.minDistanceM(), 1.02);
  EXPECT_DOUBLE_EQ(model.maxDistanceM(), 1.50);

  double current = 0.0;
  ASSERT_TRUE(model.currentForDistance(1.26, current));
  EXPECT_DOUBLE_EQ(current, 10.5);
  EXPECT_FALSE(model.currentForDistance(1.0, current));
  EXPECT_FALSE(model.currentForDistance(1.6, current));
}

TEST(DistanceCurrentModel, PchipInterpolatesWithinRangeWithoutExtrapolation)
{
  TemporaryCsv csv(
    "timestamp,command_current_a,distance_m\n"
    "\"2026-12-14 12:00:00.000\",10.0,1.00\n"
    "\"2026-12-14 12:01:00.000\",10.0,1.00\n"
    "\"2026-12-14 12:02:00.000\",10.0,1.00\n"
    "\"2026-12-14 12:03:00.000\",11.0,2.00\n"
    "\"2026-12-14 12:04:00.000\",11.0,2.00\n"
    "\"2026-12-14 12:05:00.000\",11.0,2.00\n"
    "\"2026-12-14 12:06:00.000\",12.0,3.50\n"
    "\"2026-12-14 12:07:00.000\",12.0,3.50\n"
    "\"2026-12-14 12:08:00.000\",12.0,3.50\n"
    "\"2026-12-14 12:09:00.000\",13.0,5.00\n"
    "\"2026-12-14 12:10:00.000\",13.0,5.00\n"
    "\"2026-12-14 12:11:00.000\",13.0,5.00\n");

  shoot_belt::DistanceCurrentModel model;
  std::string error;
  ASSERT_TRUE(model.load(csv.path(), "2026-12-14", 0.30, 3, "pchip", false, error)) << error;
  EXPECT_TRUE(model.usesPchip());

  double current = 0.0;
  ASSERT_TRUE(model.currentForDistance(2.75, current));
  EXPECT_GT(current, 11.0);
  EXPECT_LT(current, 12.0);

  ASSERT_TRUE(model.currentForDistance(3.50, current));
  EXPECT_DOUBLE_EQ(current, 12.0);
  EXPECT_FALSE(model.currentForDistance(5.01, current));
}

TEST(DistanceCurrentModel, ZeroThresholdDisablesOutlierRejection)
{
  TemporaryCsv csv(
    "timestamp,command_current_a,distance_m\n"
    "\"2026-12-14 12:00:00.000\",10.0,1.00\n"
    "\"2026-12-14 12:01:00.000\",10.0,1.01\n"
    "\"2026-12-14 12:02:00.000\",10.0,1.02\n"
    "\"2026-12-14 12:03:00.000\",10.0,2.00\n"
    "\"2026-12-14 12:04:00.000\",11.0,2.50\n"
    "\"2026-12-14 12:05:00.000\",11.0,2.51\n"
    "\"2026-12-14 12:06:00.000\",11.0,2.52\n");

  shoot_belt::DistanceCurrentModel model;
  std::string error;
  ASSERT_TRUE(model.load(csv.path(), "2026-12-14", 0.0, 3, "linear", false, error)) << error;
  EXPECT_EQ(entryAt(model, 0).sample_count, 4U);
  EXPECT_EQ(entryAt(model, 0).excluded_outlier_count, 0U);
  EXPECT_DOUBLE_EQ(entryAt(model, 0).mean_distance_m, 1.2575);
}


TEST(DistanceCurrentModel, HalfAmpFilterAcceptsGridValuesWithinTolerance)
{
  TemporaryCsv csv(
    "timestamp,command_current_a,distance_m\n"
    "\"2026-12-16 12:00:00.000\",10.0,1.00\n"
    "\"2026-12-16 12:01:00.000\",10.0,1.01\n"
    "\"2026-12-16 12:02:00.000\",10.0,1.02\n"
    "\"2026-12-16 12:03:00.000\",10.5000005,2.00\n"
    "\"2026-12-16 12:04:00.000\",10.5000005,2.01\n"
    "\"2026-12-16 12:05:00.000\",10.5000005,2.02\n"
    "\"2026-12-16 12:06:00.000\",11.0000009,3.00\n"
    "\"2026-12-16 12:07:00.000\",11.0000009,3.01\n"
    "\"2026-12-16 12:08:00.000\",11.0000009,3.02\n"
    "\"2026-12-16 12:09:00.000\",10.25,2.50\n"
    "\"2026-12-16 12:10:00.000\",10.25,2.51\n"
    "\"2026-12-16 12:11:00.000\",10.25,2.52\n"
    "\"2026-12-16 12:12:00.000\",10.5000015,2.40\n"
    "\"2026-12-16 12:13:00.000\",10.5000015,2.41\n"
    "\"2026-12-16 12:14:00.000\",10.5000015,2.42\n");

  shoot_belt::DistanceCurrentModel model;
  std::string error;
  ASSERT_TRUE(model.load(
      csv.path(), "2026-12-16", 0.30, 3, "linear", true, error)) << error;

  EXPECT_EQ(model.dateRecordCount(), 15U);
  EXPECT_EQ(model.validMeasurementCount(), 15U);
  EXPECT_EQ(model.currentGridExcludedCount(), 6U);
  EXPECT_EQ(model.selectedMeasurementCount(), 9U);
  ASSERT_EQ(model.entries().size(), 3U);

  EXPECT_DOUBLE_EQ(entryAt(model, 0).current_a, 10.0);
  EXPECT_DOUBLE_EQ(entryAt(model, 1).current_a, 10.5);
  EXPECT_DOUBLE_EQ(entryAt(model, 2).current_a, 11.0);
  for (const auto & entry : model.entries()) {
    EXPECT_EQ(entry.sample_count, 3U);
    EXPECT_TRUE(entry.used_in_model);
  }
  EXPECT_DOUBLE_EQ(model.minCurrentA(), 10.0);
  EXPECT_DOUBLE_EQ(model.maxCurrentA(), 11.0);
}

TEST(DistanceCurrentModel, HalfAmpFilterDisabledKeepsOtherCurrentValues)
{
  TemporaryCsv csv(
    "timestamp,command_current_a,distance_m\n"
    "\"2026-12-16 12:00:00.000\",10.25,1.00\n"
    "\"2026-12-16 12:01:00.000\",10.25,1.01\n"
    "\"2026-12-16 12:02:00.000\",10.25,1.02\n"
    "\"2026-12-16 12:03:00.000\",10.75,2.00\n"
    "\"2026-12-16 12:04:00.000\",10.75,2.01\n"
    "\"2026-12-16 12:05:00.000\",10.75,2.02\n");

  shoot_belt::DistanceCurrentModel model;
  std::string error;
  ASSERT_TRUE(model.load(
      csv.path(), "2026-12-16", 0.30, 3, "linear", false, error)) << error;

  EXPECT_EQ(model.currentGridExcludedCount(), 0U);
  EXPECT_EQ(model.selectedMeasurementCount(), 6U);
  ASSERT_EQ(model.entries().size(), 2U);
  EXPECT_DOUBLE_EQ(entryAt(model, 0).current_a, 10.25);
  EXPECT_DOUBLE_EQ(entryAt(model, 1).current_a, 10.75);
}


TEST(DistanceCurrentModel, ShiftsEveryFiniteMeanAndInterpolationRangeInMemory)
{
  TemporaryCsv csv(
    "timestamp,command_current_a,distance_m\n"
    "\"2026-12-21 12:00:00.000\",10.0,1.00\n"
    "\"2026-12-21 12:01:00.000\",10.0,1.01\n"
    "\"2026-12-21 12:02:00.000\",10.0,1.02\n"
    "\"2026-12-21 12:03:00.000\",11.0,2.00\n"
    "\"2026-12-21 12:04:00.000\",11.0,2.01\n"
    "\"2026-12-21 12:05:00.000\",11.0,2.02\n"
    "\"2026-12-21 12:06:00.000\",12.0,3.00\n"
    "\"2026-12-21 12:07:00.000\",12.0,3.01\n"
    "\"2026-12-21 12:08:00.000\",12.0,3.02\n");

  shoot_belt::DistanceCurrentModel model;
  std::string error;
  ASSERT_TRUE(model.load(
      csv.path(), "2026-12-21", 0.30, 3, "linear", false, error)) << error;

  ASSERT_TRUE(model.shiftMeanDistances(0.25, error)) << error;
  EXPECT_NEAR(entryAt(model, 0).mean_distance_m, 1.26, 1.0e-12);
  EXPECT_NEAR(entryAt(model, 1).mean_distance_m, 2.26, 1.0e-12);
  EXPECT_NEAR(entryAt(model, 2).mean_distance_m, 3.26, 1.0e-12);
  EXPECT_NEAR(model.minDistanceM(), 1.26, 1.0e-12);
  EXPECT_NEAR(model.maxDistanceM(), 3.26, 1.0e-12);

  double current = 0.0;
  ASSERT_TRUE(model.currentForDistance(2.26, current));
  EXPECT_DOUBLE_EQ(current, 11.0);

  // A rejected shift must leave all values and the interpolation range intact.
  ASSERT_FALSE(model.shiftMeanDistances(-3.02, error));
  EXPECT_NEAR(entryAt(model, 0).mean_distance_m, 1.26, 1.0e-12);
  EXPECT_NEAR(model.minDistanceM(), 1.26, 1.0e-12);

  ASSERT_TRUE(model.shiftMeanDistances(-0.10, error)) << error;
  EXPECT_NEAR(entryAt(model, 0).mean_distance_m, 1.16, 1.0e-12);
  EXPECT_NEAR(model.minDistanceM(), 1.16, 1.0e-12);
}
