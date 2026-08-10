#ifndef PLAN_MANAGE_PASS_THROUGH_CONSTRAINT_H
#define PLAN_MANAGE_PASS_THROUGH_CONSTRAINT_H

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>
#include <limits>

#include <bspline_opt/uniform_bspline.h>

namespace ego_planner
{

struct PassThroughCheck
{
  bool crosses_plane{false};
  double lateral_distance{0.0};
};

inline PassThroughCheck evaluatePassThroughConstraint(
    UniformBspline &trajectory, const Eigen::Vector3d &center,
    const Eigen::Vector3d &direction, const double sample_period = 0.01)
{
  PassThroughCheck result;
  const double direction_norm = direction.norm();
  if (!std::isfinite(direction_norm) || direction_norm < 1e-6 ||
      !std::isfinite(sample_period) || sample_period <= 0.0)
  {
    result.lateral_distance = std::numeric_limits<double>::infinity();
    return result;
  }

  const Eigen::Vector3d unit_direction = direction / direction_norm;
  const double duration = trajectory.getTimeSum();
  Eigen::Vector3d previous = trajectory.evaluateDeBoorT(0.0);
  double previous_signed = (previous - center).dot(unit_direction);
  if (previous_signed >= 0.0)
  {
    result.crosses_plane = true;
    result.lateral_distance =
        ((previous - center) - previous_signed * unit_direction).norm();
    return result;
  }

  for (double time = std::min(sample_period, duration);
       time <= duration + 1e-9;
       time = std::min(duration, time + sample_period))
  {
    const Eigen::Vector3d current = trajectory.evaluateDeBoorT(time);
    const double current_signed = (current - center).dot(unit_direction);
    if (current_signed >= 0.0)
    {
      const double denominator = current_signed - previous_signed;
      const double alpha = denominator > 1e-9
                               ? -previous_signed / denominator
                               : 1.0;
      const Eigen::Vector3d crossing =
          previous + std::max(0.0, std::min(alpha, 1.0)) *
                         (current - previous);
      const Eigen::Vector3d offset = crossing - center;
      result.crosses_plane = true;
      result.lateral_distance =
          (offset - offset.dot(unit_direction) * unit_direction).norm();
      return result;
    }
    if (time >= duration)
      break;
    previous = current;
    previous_signed = current_signed;
  }
  return result;
}

} // namespace ego_planner

#endif
