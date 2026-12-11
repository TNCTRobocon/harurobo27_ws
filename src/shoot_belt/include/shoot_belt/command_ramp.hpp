#ifndef SHOOT_BELT__COMMAND_RAMP_HPP_
#define SHOOT_BELT__COMMAND_RAMP_HPP_

#include <cmath>
#include <stdexcept>

namespace shoot_belt
{

// Move a command toward its target without exceeding the configured rate.
// elapsed_sec is measured with a monotonic clock by the caller.
inline double rampTowards(
  double current,
  double target,
  double rate_per_sec,
  double elapsed_sec)
{
  if (!std::isfinite(current) || !std::isfinite(target) ||
    !std::isfinite(rate_per_sec) || rate_per_sec <= 0.0 ||
    !std::isfinite(elapsed_sec) || elapsed_sec < 0.0)
  {
    throw std::invalid_argument("Invalid command-ramp input");
  }

  const double difference = target - current;
  const double max_change = rate_per_sec * elapsed_sec;
  if (std::abs(difference) <= max_change) {
    return target;
  }
  return current + std::copysign(max_change, difference);
}

}  // namespace shoot_belt

#endif  // SHOOT_BELT__COMMAND_RAMP_HPP_
