#ifndef PLAN_MANAGE_TRAJECTORY_TIMING_H
#define PLAN_MANAGE_TRAJECTORY_TIMING_H

#include <algorithm>
#include <cmath>
#include <limits>

namespace ego_planner
{

inline double accelerationLimitedTraversalTime(
    const double distance, const double start_speed, const double end_speed,
    const double max_speed, const double max_acceleration)
{
  if (!std::isfinite(distance) || !std::isfinite(start_speed) ||
      !std::isfinite(end_speed) || !std::isfinite(max_speed) ||
      !std::isfinite(max_acceleration) || distance <= 0.0 ||
      max_speed <= 0.0 || max_acceleration <= 0.0)
    return std::numeric_limits<double>::infinity();

  const double v0 = std::min(std::max(start_speed, 0.0), max_speed);
  const double v1 = std::min(std::max(end_speed, 0.0), max_speed);
  const double accel_distance =
      std::max(0.0, (max_speed * max_speed - v0 * v0) /
                        (2.0 * max_acceleration));
  const double decel_distance =
      std::max(0.0, (max_speed * max_speed - v1 * v1) /
                        (2.0 * max_acceleration));

  if (accel_distance + decel_distance <= distance)
  {
    return (max_speed - v0) / max_acceleration +
           (distance - accel_distance - decel_distance) / max_speed +
           (max_speed - v1) / max_acceleration;
  }

  const double peak_squared =
      max_acceleration * distance + 0.5 * (v0 * v0 + v1 * v1);
  const double peak_speed = std::sqrt(std::max(peak_squared, 0.0));
  if (peak_speed + 1e-9 >= std::max(v0, v1))
  {
    return (peak_speed - v0) / max_acceleration +
           (peak_speed - v1) / max_acceleration;
  }

  // The requested endpoint speed cannot be reached over this distance under
  // the scalar model. Return a finite lower bound; the full 3D feasibility
  // check will lengthen or reject the generated trajectory.
  return std::max(
      std::fabs(v1 - v0) / max_acceleration,
      distance / std::max(std::max(v0, v1), 0.05));
}

} // namespace ego_planner

#endif
