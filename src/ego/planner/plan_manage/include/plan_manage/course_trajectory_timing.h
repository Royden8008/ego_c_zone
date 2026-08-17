#ifndef _COURSE_TRAJECTORY_TIMING_H_
#define _COURSE_TRAJECTORY_TIMING_H_

#include <algorithm>
#include <cmath>

namespace ego_planner
{

inline double boundedCourseTimeStretchStep(
    const double required_ratio,
    const double cumulative_stretch,
    const double max_step,
    const double max_total,
    const double margin)
{
  if (!std::isfinite(required_ratio) || !std::isfinite(cumulative_stretch) ||
      !std::isfinite(max_step) || !std::isfinite(max_total) ||
      !std::isfinite(margin) || required_ratio <= 1.0 ||
      cumulative_stretch < 1.0 || max_step <= 1.0 ||
      max_total <= 1.0 || margin < 1.0)
  {
    return 1.0;
  }

  const double remaining = max_total / cumulative_stretch;
  if (remaining <= 1.0 + 1e-6)
    return 1.0;

  return std::min(std::min(required_ratio * margin, max_step), remaining);
}

} // namespace ego_planner

#endif
