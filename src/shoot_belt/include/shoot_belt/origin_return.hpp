#ifndef SHOOT_BELT__ORIGIN_RETURN_HPP_
#define SHOOT_BELT__ORIGIN_RETURN_HPP_

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <utility>

namespace shoot_belt
{

struct OriginReturnWindow
{
  double lower_mm;
  double upper_mm;
};

// The slow zone is [n * interval, n * interval + width] for n >= 0.
// A zero width disables the zone. Negative positions are outside all zones.
inline bool isInOriginReturnSlowZone(
  double position_mm,
  double interval_mm,
  double zone_width_mm)
{
  if (!std::isfinite(position_mm) || !std::isfinite(interval_mm) ||
    !std::isfinite(zone_width_mm) || position_mm < 0.0 ||
    interval_mm <= 0.0 || zone_width_mm <= 0.0 || zone_width_mm >= interval_mm)
  {
    return false;
  }

  const double offset_mm = std::fmod(position_mm, interval_mm);
  return offset_mm <= zone_width_mm;
}

// For a zero duration, compare only the newest two distinct position samples.
// For a positive duration, preserve the sample at or immediately before the
// beginning of the requested time window to evaluate a complete rolling window.
template<typename TimePointT, typename DurationT>
inline bool hasStablePositionWindow(
  std::deque<std::pair<TimePointT, double>> & samples,
  const TimePointT & now,
  const DurationT & stable_duration,
  double tolerance_mm,
  double & observed_range_mm)
{
  observed_range_mm = std::numeric_limits<double>::infinity();
  if (samples.empty() || stable_duration < DurationT::zero() ||
    !std::isfinite(tolerance_mm) || tolerance_mm < 0.0)
  {
    return false;
  }

  if (stable_duration == DurationT::zero()) {
    while (samples.size() > 2U) {
      samples.pop_front();
    }

    if (samples.size() < 2U ||
      samples.back().first <= samples[samples.size() - 2U].first ||
      !std::isfinite(samples[samples.size() - 2U].second) ||
      !std::isfinite(samples.back().second))
    {
      return false;
    }

    observed_range_mm = std::abs(
      samples.back().second - samples[samples.size() - 2U].second);
    return observed_range_mm <= tolerance_mm;
  }

  while (samples.size() > 1U &&
    (now - samples[1].first) >= stable_duration)
  {
    samples.pop_front();
  }

  if (samples.size() < 2U ||
    (samples.back().first - samples.front().first) < stable_duration)
  {
    return false;
  }

  double min_position = std::numeric_limits<double>::infinity();
  double max_position = -std::numeric_limits<double>::infinity();
  for (const auto & sample : samples) {
    if (!std::isfinite(sample.second)) {
      return false;
    }
    min_position = std::min(min_position, sample.second);
    max_position = std::max(max_position, sample.second);
  }

  observed_range_mm = max_position - min_position;
  return observed_range_mm <= tolerance_mm;
}

// Tracks whether consecutive current-feedback samples remain at or above
// an absolute-current threshold for the requested duration. Call update()
// only when a new feedback sample arrives. A sample below the threshold
// resets the active interval; non-finite samples or invalid settings also
// reset the detector.
template<typename TimePointT, typename DurationT>
class CurrentThresholdDetector
{
public:
  bool update(
    const TimePointT & sample_time,
    double current_a,
    double threshold_a,
    const DurationT & stable_duration)
  {
    if (!std::isfinite(current_a) || !std::isfinite(threshold_a) ||
      threshold_a <= 0.0 || stable_duration < DurationT::zero())
    {
      reset();
      return false;
    }

    if (have_sample_ && sample_time <= last_sample_time_) {
      return false;
    }

    last_sample_time_ = sample_time;
    have_sample_ = true;

    if (std::abs(current_a) < threshold_a) {
      active_ = false;
      return false;
    }

    if (!active_) {
      active_ = true;
      threshold_start_time_ = sample_time;
    }

    return (sample_time - threshold_start_time_) >= stable_duration;
  }

  void reset()
  {
    have_sample_ = false;
    active_ = false;
    last_sample_time_ = TimePointT{};
    threshold_start_time_ = TimePointT{};
  }

private:
  bool have_sample_{false};
  bool active_{false};
  TimePointT last_sample_time_{};
  TimePointT threshold_start_time_{};
};

// Combines position stability and absolute-current threshold detection.
// Each input stream updates only its own condition; isDetected() becomes true
// only while both most-recent conditions are satisfied. Freshness/timeouts for
// each stream are enforced by the caller.
template<typename TimePointT, typename DurationT>
class PositionAndCurrentDetector
{
public:
  bool updatePosition(
    const TimePointT & sample_time,
    double position_mm,
    const DurationT & stable_duration,
    double tolerance_mm)
  {
    if (have_position_sample_ && sample_time <= last_position_sample_time_) {
      return isDetected();
    }

    last_position_sample_time_ = sample_time;
    have_position_sample_ = true;
    position_samples_.emplace_back(sample_time, position_mm);
    position_is_stable_ = hasStablePositionWindow(
      position_samples_, sample_time, stable_duration, tolerance_mm,
      position_range_mm_);
    return isDetected();
  }

  bool updateCurrent(
    const TimePointT & sample_time,
    double current_a,
    double threshold_a,
    const DurationT & stable_duration)
  {
    if (have_current_sample_ && sample_time <= last_current_sample_time_) {
      return isDetected();
    }

    last_current_sample_time_ = sample_time;
    have_current_sample_ = true;
    current_is_above_threshold_ = current_detector_.update(
      sample_time, current_a, threshold_a, stable_duration);
    return isDetected();
  }

  bool isDetected() const
  {
    return position_is_stable_ && current_is_above_threshold_;
  }

  double positionRangeMm() const
  {
    return position_range_mm_;
  }

  void reset()
  {
    position_samples_.clear();
    current_detector_.reset();
    have_position_sample_ = false;
    have_current_sample_ = false;
    position_is_stable_ = false;
    current_is_above_threshold_ = false;
    last_position_sample_time_ = TimePointT{};
    last_current_sample_time_ = TimePointT{};
    position_range_mm_ = std::numeric_limits<double>::infinity();
  }

private:
  std::deque<std::pair<TimePointT, double>> position_samples_;
  CurrentThresholdDetector<TimePointT, DurationT> current_detector_;
  bool have_position_sample_{false};
  bool have_current_sample_{false};
  bool position_is_stable_{false};
  bool current_is_above_threshold_{false};
  TimePointT last_position_sample_time_{};
  TimePointT last_current_sample_time_{};
  double position_range_mm_{std::numeric_limits<double>::infinity()};
};

// Select the first non-negative window whose upper edge is not behind the
// current position. Each window is
// [n * interval + start_offset, n * interval + end_offset] for n >= 0.
// If the current position is already inside a window, that window is returned;
// a position before the first window or in a gap selects the next applicable window.
inline OriginReturnWindow selectOriginReturnWindow(
  double current_position_mm,
  double interval_mm,
  double start_offset_mm,
  double end_offset_mm)
{
  if (!std::isfinite(current_position_mm) ||
    !std::isfinite(interval_mm) ||
    !std::isfinite(start_offset_mm) ||
    !std::isfinite(end_offset_mm) ||
    interval_mm <= 0.0 ||
    start_offset_mm < 0.0 ||
    end_offset_mm <= start_offset_mm ||
    end_offset_mm >= interval_mm)
  {
    throw std::invalid_argument("Invalid origin-return position or window dimensions");
  }

  const long double position = static_cast<long double>(current_position_mm);
  const long double interval = static_cast<long double>(interval_mm);
  const long double start_offset = static_cast<long double>(start_offset_mm);
  const long double end_offset = static_cast<long double>(end_offset_mm);

  long double index = std::max(
    0.0L, std::ceil((position - end_offset) / interval));
  long double lower = index * interval + start_offset;
  long double upper = index * interval + end_offset;

  // Correct a possible floating-point rounding edge so upper is never below
  // the measured position.
  if (upper < position) {
    index += 1.0L;
    lower = index * interval + start_offset;
    upper = index * interval + end_offset;
  }

  const long double max_double =
    static_cast<long double>(std::numeric_limits<double>::max());
  if (!std::isfinite(lower) || !std::isfinite(upper) ||
    lower > max_double || upper > max_double)
  {
    throw std::overflow_error("Origin-return window exceeds double range");
  }

  return {
    static_cast<double>(lower),
    static_cast<double>(upper)};
}

}  // namespace shoot_belt

#endif  // SHOOT_BELT__ORIGIN_RETURN_HPP_
