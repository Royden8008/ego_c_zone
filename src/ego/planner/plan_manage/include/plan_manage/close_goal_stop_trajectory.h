#ifndef PLAN_MANAGE_CLOSE_GOAL_STOP_TRAJECTORY_H
#define PLAN_MANAGE_CLOSE_GOAL_STOP_TRAJECTORY_H

#include <Eigen/Eigen>

#include <cmath>
#include <limits>
#include <vector>

#include <bspline_opt/uniform_bspline.h>
#include <plan_manage/terminal_state_control_points.h>
#include <plan_manage/trajectory_timing.h>
#include <traj_utils/polynomial_traj.h>

namespace ego_planner
{

inline bool isCloseGoalStopSegment(
    const bool enabled, const bool fix_terminal_state,
    const Eigen::Vector3d &start, const Eigen::Vector3d &goal,
    const Eigen::Vector3d &start_velocity,
    const Eigen::Vector3d &goal_velocity,
    const double max_distance, const double max_start_speed)
{
  if (!enabled || !fix_terminal_state || !start.allFinite() ||
      !goal.allFinite() || !start_velocity.allFinite() ||
      !goal_velocity.allFinite() || !std::isfinite(max_distance) ||
      !std::isfinite(max_start_speed) || max_distance <= 0.0 ||
      max_start_speed <= 0.0)
    return false;

  const double distance = (goal - start).norm();
  return distance > 1e-3 && distance <= max_distance &&
         start_velocity.norm() <= max_start_speed &&
         goal_velocity.norm() <= 1e-3;
}

inline double closeGoalStopDuration(
    const double distance, const double start_speed,
    const double max_speed, const double max_acceleration,
    const double time_scale)
{
  if (!std::isfinite(distance) || !std::isfinite(start_speed) ||
      !std::isfinite(max_speed) || !std::isfinite(max_acceleration) ||
      !std::isfinite(time_scale) || distance <= 0.0 || start_speed < 0.0 ||
      max_speed <= 0.0 || max_acceleration <= 0.0 || time_scale < 1.0)
    return std::numeric_limits<double>::infinity();

  return accelerationLimitedTraversalTime(
             distance, start_speed, 0.0, max_speed, max_acceleration) *
         time_scale;
}

inline bool buildCloseGoalStopBspline(
    const Eigen::Vector3d &start, const Eigen::Vector3d &start_velocity,
    const Eigen::Vector3d &start_acceleration,
    const Eigen::Vector3d &goal, const double duration,
    UniformBspline &trajectory, Eigen::MatrixXd &control_points)
{
  if (!start.allFinite() || !start_velocity.allFinite() ||
      !start_acceleration.allFinite() || !goal.allFinite() ||
      !std::isfinite(duration) || duration <= 0.0 ||
      (goal - start).norm() <= 1e-3)
    return false;

  constexpr int kSampleIntervals = 10;
  const double interval = duration / static_cast<double>(kSampleIntervals);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  PolynomialTraj polynomial = PolynomialTraj::one_segment_traj_gen(
      start, start_velocity, start_acceleration, goal, zero, zero, duration);

  std::vector<Eigen::Vector3d> samples;
  samples.reserve(kSampleIntervals + 1);
  for (int i = 0; i <= kSampleIntervals; ++i)
    samples.push_back(polynomial.evaluate(interval * i));

  std::vector<Eigen::Vector3d> derivatives{
      start_velocity, zero, start_acceleration, zero};
  UniformBspline::parameterizeToBspline(
      interval, samples, derivatives, control_points);
  if (control_points.cols() < 6 ||
      !enforceCubicTerminalStateControlPoints(
          control_points, interval, goal, zero, zero))
    return false;

  trajectory.setUniformBspline(control_points, 3, interval);
  return true;
}

} // namespace ego_planner

#endif
