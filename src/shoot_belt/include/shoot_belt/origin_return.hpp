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

// Keep the sample at or immediately before the beginning of the requested
// time window. Removing the front sample is allowed only when the *next*
// sample still spans the complete stable duration with the newest sample.
// This preserves enough history to evaluate a full rolling window.
template<typename TimePointT, typename DurationT>
inline bool hasStablePositionWindow(
  std::deque<std::pair<TimePointT, double>> & samples,
  const TimePointT & now,
  const DurationT & stable_duration,
  double tolerance_mm,
  double & observed_range_mm)
{
  observed_range_mm = std::numeric_limits<double>::infinity();
  if (samples.empty() || stable_duration <= DurationT::zero() ||
    !std::isfinite(tolerance_mm) || tolerance_mm < 0.0)
  {
    return false;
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

// Select the first non-negative window whose upper edge is not behind the
// current position. If the current position is already inside a window,
// that window is returned; a position in a gap selects the next window.
inline OriginReturnWindow selectOriginReturnWindow(
  double current_position_mm,
  double interval_mm,
  double window_width_mm)
{
  if (!std::isfinite(current_position_mm) ||
    !std::isfinite(interval_mm) ||
    !std::isfinite(window_width_mm) ||
    interval_mm <= 0.0 ||
    window_width_mm <= 0.0 ||
    window_width_mm >= interval_mm)
  {
    throw std::invalid_argument("Invalid origin-return position or window dimensions");
  }

  const long double position = static_cast<long double>(current_position_mm);
  const long double interval = static_cast<long double>(interval_mm);
  const long double width = static_cast<long double>(window_width_mm);

  long double index = std::max(0.0L, std::ceil((position - width) / interval));
  long double lower = index * interval;
  long double upper = lower + width;

  // Correct a possible floating-point rounding edge so upper is never below
  // the measured position.
  if (upper < position) {
    index += 1.0L;
    lower = index * interval;
    upper = lower + width;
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
