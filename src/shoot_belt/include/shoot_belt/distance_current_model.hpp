#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace shoot_belt
{

struct DistanceCalibrationEntry
{
  double current_a{0.0};
  double mean_distance_m{std::numeric_limits<double>::quiet_NaN()};
  std::size_t sample_count{0};
  std::size_t raw_sample_count{0};
  std::size_t excluded_outlier_count{0};
  bool used_in_model{false};
  std::string status;
};

class DistanceCurrentModel
{
public:
  bool load(
    const std::string & csv_path,
    const std::string & experiment_date,
    double outlier_threshold_m,
    std::size_t min_samples_per_current,
    const std::string & interpolation_method,
    bool half_amp_current_filter_enabled,
    std::string & error)
  {
    clear();
    error.clear();

    if (!isDateFormatValid(experiment_date)) {
      error = "experiment date must use YYYY-MM-DD";
      return false;
    }
    if (!std::isfinite(outlier_threshold_m) || outlier_threshold_m < 0.0) {
      error = "outlier threshold must be finite and >= 0";
      return false;
    }
    if (min_samples_per_current < 2) {
      error = "minimum samples per current must be >= 2";
      return false;
    }
    if (interpolation_method == "linear") {
      use_pchip_ = false;
    } else if (interpolation_method == "pchip") {
      use_pchip_ = true;
    } else {
      error = "interpolation method must be 'linear' or 'pchip'";
      return false;
    }

    std::ifstream input(csv_path);
    if (!input.is_open()) {
      error = "could not open summary CSV: " + csv_path;
      return false;
    }

    std::string line;
    if (!std::getline(input, line)) {
      error = "summary CSV is empty";
      return false;
    }
    const auto headers = parseCsvLine(line);
    const auto timestamp_index = findHeader(headers, "timestamp");
    const auto current_index = findHeader(headers, "command_current_a");
    const auto distance_index = findHeader(headers, "distance_m");
    if (!timestamp_index || !current_index || !distance_index) {
      error = "summary CSV must contain timestamp, command_current_a, and distance_m";
      return false;
    }

    half_amp_current_filter_enabled_ = half_amp_current_filter_enabled;

    std::map<std::int64_t, std::vector<double>> grouped_distances;
    std::map<std::int64_t, double> grouped_current_sums;
    std::map<std::int64_t, std::size_t> grouped_current_counts;

    while (std::getline(input, line)) {
      if (line.empty()) {
        continue;
      }
      const auto columns = parseCsvLine(line);
      const auto max_index = std::max({*timestamp_index, *current_index, *distance_index});
      if (columns.size() <= max_index) {
        ++invalid_record_count_;
        continue;
      }

      const std::string timestamp = trim(columns[*timestamp_index]);
      if (timestamp.size() < 10 || timestamp.compare(0, 10, experiment_date) != 0) {
        continue;
      }
      ++date_record_count_;

      double current_a = 0.0;
      double distance_m = 0.0;
      if (!parseFiniteDouble(columns[*current_index], current_a) ||
        !parseFiniteDouble(columns[*distance_index], distance_m) ||
        current_a <= 0.0 || distance_m <= 0.0)
      {
        ++invalid_record_count_;
        continue;
      }

      ++valid_measurement_count_;

      if (half_amp_current_filter_enabled_) {
        const double nearest_half_amp = std::round(current_a * 2.0) / 2.0;
        if (std::abs(current_a - nearest_half_amp) > kCurrentGridToleranceA) {
          ++current_grid_excluded_count_;
          continue;
        }
        // Normalize accepted values to the nominal 0.5 A grid point so tiny
        // floating-point/CSV deviations cannot split one current group.
        current_a = nearest_half_amp;
      }

      // The measurement CSV writes current values to six decimal places.
      // Quantizing the grouping key to 0.001 A merges harmless CSV rounding noise.
      const auto key = static_cast<std::int64_t>(std::llround(current_a * 1000.0));
      grouped_distances[key].push_back(distance_m);
      grouped_current_sums[key] += current_a;
      ++grouped_current_counts[key];
      ++selected_measurement_count_;
    }

    if (selected_measurement_count_ == 0) {
      error = half_amp_current_filter_enabled_ ?
        "no valid positive measurements remained after the 0.5 A current-grid filter for " +
        experiment_date :
        "no valid positive command_current_a/distance_m records for " + experiment_date;
      return false;
    }

    for (const auto & item : grouped_distances) {
      const auto key = item.first;
      const auto & distances = item.second;
      DistanceCalibrationEntry entry;
      entry.current_a = grouped_current_sums[key] /
        static_cast<double>(grouped_current_counts[key]);
      entry.raw_sample_count = distances.size();

      std::vector<double> sorted = distances;
      std::sort(sorted.begin(), sorted.end());
      const double median = medianOfSorted(sorted);
      std::vector<double> retained;
      retained.reserve(distances.size());

      for (const double distance : distances) {
        if (outlier_threshold_m > 0.0 &&
          std::abs(distance - median) > outlier_threshold_m)
        {
          ++entry.excluded_outlier_count;
        } else {
          retained.push_back(distance);
        }
      }

      entry.sample_count = retained.size();
      if (!retained.empty()) {
        double sum = 0.0;
        for (const double distance : retained) {
          sum += distance;
        }
        entry.mean_distance_m = sum / static_cast<double>(retained.size());
      }

      if (entry.sample_count < min_samples_per_current) {
        entry.status = "LOW_SAMPLES";
      } else {
        entry.status = "CANDIDATE";
      }
      entries_.push_back(std::move(entry));
    }

    // Use only the first contiguous increasing-current/increasing-distance
    // segment. A low-sample or non-monotonic point terminates the usable range;
    // higher-current points are not reconnected across that break.
    bool segment_started = false;
    bool segment_ended = false;
    double previous_distance_m = 0.0;

    for (auto & entry : entries_) {
      if (segment_ended) {
        if (entry.status == "CANDIDATE") {
          entry.status = "OUTSIDE_INTERVAL";
        }
        continue;
      }
      if (entry.status == "LOW_SAMPLES") {
        if (segment_started) {
          segment_ended = true;
        }
        continue;
      }
      if (!segment_started) {
        segment_started = true;
      } else if (!(entry.mean_distance_m > previous_distance_m + 1.0e-9)) {
        entry.status = "NON_MONOTONIC";
        segment_ended = true;
        continue;
      }

      entry.status = "USED";
      entry.used_in_model = true;
      points_.push_back({entry.mean_distance_m, entry.current_a});
      previous_distance_m = entry.mean_distance_m;
    }

    if (points_.size() < 2) {
      error = "fewer than two current groups form a usable monotonic interval";
      return false;
    }

    calculatePchipSlopes();
    ready_ = true;
    return true;
  }

  // Translate every finite group mean and every point used by the
  // interpolation model. The source CSV is never modified.
  bool shiftMeanDistances(double delta_m, std::string & error)
  {
    error.clear();
    if (!ready_) {
      error = "distance model is not ready";
      return false;
    }
    if (!std::isfinite(delta_m)) {
      error = "distance correction must be finite";
      return false;
    }

    for (const auto & entry : entries_) {
      if (std::isfinite(entry.mean_distance_m) &&
        !(entry.mean_distance_m + delta_m > 0.0))
      {
        error = "correction would make a calibration mean non-positive";
        return false;
      }
    }

    for (auto & entry : entries_) {
      if (std::isfinite(entry.mean_distance_m)) {
        entry.mean_distance_m += delta_m;
      }
    }
    for (auto & point : points_) {
      point.distance_m += delta_m;
    }

    // A constant translation does not change the curve shape, but recalculating
    // slopes keeps the model self-consistent and robust to floating-point drift.
    calculatePchipSlopes();
    return true;
  }

  bool currentForDistance(double distance_m, double & current_a) const
  {
    if (!ready_ || !std::isfinite(distance_m) ||
      distance_m < minDistanceM() - 1.0e-9 ||
      distance_m > maxDistanceM() + 1.0e-9)
    {
      return false;
    }

    if (distance_m <= points_.front().distance_m) {
      current_a = points_.front().current_a;
      return true;
    }
    if (distance_m >= points_.back().distance_m) {
      current_a = points_.back().current_a;
      return true;
    }

    const auto upper = std::upper_bound(
      points_.begin(), points_.end(), distance_m,
      [](double value, const Point & point) {
        return value < point.distance_m;
      });
    const std::size_t index = static_cast<std::size_t>(
      std::distance(points_.begin(), upper) - 1);
    const Point & left = points_[index];
    const Point & right = points_[index + 1];
    const double h = right.distance_m - left.distance_m;
    const double t = (distance_m - left.distance_m) / h;

    if (!use_pchip_) {
      current_a = left.current_a + t * (right.current_a - left.current_a);
      return std::isfinite(current_a);
    }

    const double t2 = t * t;
    const double t3 = t2 * t;
    const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
    const double h10 = t3 - 2.0 * t2 + t;
    const double h01 = -2.0 * t3 + 3.0 * t2;
    const double h11 = t3 - t2;
    current_a =
      h00 * left.current_a +
      h10 * h * pchip_slopes_[index] +
      h01 * right.current_a +
      h11 * h * pchip_slopes_[index + 1];
    return std::isfinite(current_a);
  }

  static constexpr double currentGridToleranceA() {return kCurrentGridToleranceA;}
  bool ready() const {return ready_;}
  bool usesPchip() const {return use_pchip_;}
  const std::vector<DistanceCalibrationEntry> & entries() const {return entries_;}
  std::size_t dateRecordCount() const {return date_record_count_;}
  std::size_t validMeasurementCount() const {return valid_measurement_count_;}
  std::size_t currentGridExcludedCount() const {return current_grid_excluded_count_;}
  std::size_t selectedMeasurementCount() const {return selected_measurement_count_;}
  std::size_t invalidRecordCount() const {return invalid_record_count_;}
  std::size_t modelPointCount() const {return points_.size();}
  double minCurrentA() const {return ready_ ? points_.front().current_a : 0.0;}
  double maxCurrentA() const {return ready_ ? points_.back().current_a : 0.0;}
  double minDistanceM() const {return ready_ ? points_.front().distance_m : 0.0;}
  double maxDistanceM() const {return ready_ ? points_.back().distance_m : 0.0;}

private:
  static constexpr double kCurrentGridToleranceA = 1.0e-6;

  struct Point
  {
    double distance_m;
    double current_a;
  };

  static std::string trim(const std::string & value)
  {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
      return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
  }

  static std::vector<std::string> parseCsvLine(const std::string & line)
  {
    std::vector<std::string> fields;
    std::string field;
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
      const char ch = line[i];
      if (ch == '"') {
        if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
          field.push_back('"');
          ++i;
        } else {
          quoted = !quoted;
        }
      } else if (ch == ',' && !quoted) {
        fields.push_back(field);
        field.clear();
      } else {
        field.push_back(ch);
      }
    }
    fields.push_back(field);
    return fields;
  }

  static std::optional<std::size_t> findHeader(
    const std::vector<std::string> & headers, const std::string & name)
  {
    for (std::size_t i = 0; i < headers.size(); ++i) {
      if (trim(headers[i]) == name) {
        return i;
      }
    }
    return std::nullopt;
  }

  static bool parseFiniteDouble(const std::string & text, double & value)
  {
    const std::string cleaned = trim(text);
    if (cleaned.empty()) {
      return false;
    }
    try {
      std::size_t consumed = 0;
      value = std::stod(cleaned, &consumed);
      return consumed == cleaned.size() && std::isfinite(value);
    } catch (...) {
      return false;
    }
  }

  static bool isDateFormatValid(const std::string & date)
  {
    if (date.size() != 10 || date[4] != '-' || date[7] != '-') {
      return false;
    }
    for (std::size_t i = 0; i < date.size(); ++i) {
      if (i == 4 || i == 7) {
        continue;
      }
      if (date[i] < '0' || date[i] > '9') {
        return false;
      }
    }
    return true;
  }

  static double medianOfSorted(const std::vector<double> & sorted)
  {
    const std::size_t middle = sorted.size() / 2;
    if (sorted.size() % 2 == 0) {
      return (sorted[middle - 1] + sorted[middle]) / 2.0;
    }
    return sorted[middle];
  }

  void clear()
  {
    ready_ = false;
    use_pchip_ = true;
    half_amp_current_filter_enabled_ = false;
    entries_.clear();
    points_.clear();
    pchip_slopes_.clear();
    date_record_count_ = 0;
    valid_measurement_count_ = 0;
    current_grid_excluded_count_ = 0;
    selected_measurement_count_ = 0;
    invalid_record_count_ = 0;
  }

  void calculatePchipSlopes()
  {
    const std::size_t count = points_.size();
    pchip_slopes_.assign(count, 0.0);
    if (count < 2) {
      return;
    }

    std::vector<double> h(count - 1, 0.0);
    std::vector<double> delta(count - 1, 0.0);
    for (std::size_t i = 0; i + 1 < count; ++i) {
      h[i] = points_[i + 1].distance_m - points_[i].distance_m;
      delta[i] = (points_[i + 1].current_a - points_[i].current_a) / h[i];
    }

    if (count == 2) {
      pchip_slopes_[0] = delta[0];
      pchip_slopes_[1] = delta[0];
      return;
    }

    for (std::size_t i = 1; i + 1 < count; ++i) {
      if (delta[i - 1] <= 0.0 || delta[i] <= 0.0) {
        pchip_slopes_[i] = 0.0;
        continue;
      }
      const double w1 = 2.0 * h[i] + h[i - 1];
      const double w2 = h[i] + 2.0 * h[i - 1];
      pchip_slopes_[i] =
        (w1 + w2) / (w1 / delta[i - 1] + w2 / delta[i]);
    }

    pchip_slopes_.front() = endpointSlope(h[0], h[1], delta[0], delta[1]);
    pchip_slopes_.back() = endpointSlope(
      h[count - 2], h[count - 3], delta[count - 2], delta[count - 3]);
  }

  static double endpointSlope(
    double h0, double h1, double delta0, double delta1)
  {
    double slope = ((2.0 * h0 + h1) * delta0 - h0 * delta1) / (h0 + h1);
    if (slope <= 0.0) {
      return 0.0;
    }
    if (delta0 > 0.0 && delta1 <= 0.0 && slope > 3.0 * delta0) {
      return 3.0 * delta0;
    }
    if (delta0 > 0.0 && delta1 > 0.0) {
      return std::min(slope, 3.0 * delta0);
    }
    return slope;
  }

  bool ready_{false};
  bool use_pchip_{true};
  bool half_amp_current_filter_enabled_{false};
  std::vector<DistanceCalibrationEntry> entries_;
  std::vector<Point> points_;
  std::vector<double> pchip_slopes_;
  std::size_t date_record_count_{0};
  std::size_t valid_measurement_count_{0};
  std::size_t current_grid_excluded_count_{0};
  std::size_t selected_measurement_count_{0};
  std::size_t invalid_record_count_{0};
};

}  // namespace shoot_belt
