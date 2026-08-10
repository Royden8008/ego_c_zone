#ifndef _TERMINAL_STATE_CONTROL_POINTS_H_
#define _TERMINAL_STATE_CONTROL_POINTS_H_

#include <Eigen/Eigen>
#include <bspline_opt/uniform_bspline.h>
#include <cmath>

namespace ego_planner
{

inline bool enforceCubicTerminalStateControlPoints(
    Eigen::MatrixXd &control_points,
    const double interval,
    const Eigen::Vector3d &position,
    const Eigen::Vector3d &velocity,
    const Eigen::Vector3d &acceleration)
{
  if (control_points.rows() != 3 || control_points.cols() < 3 ||
      !std::isfinite(interval) || interval <= 0.0 ||
      !position.allFinite() || !velocity.allFinite() || !acceleration.allFinite())
  {
    return false;
  }

  const Eigen::Vector3d scaled_acceleration = interval * interval * acceleration;
  const Eigen::Vector3d terminal_mean = position + scaled_acceleration / 3.0;
  const int last = control_points.cols() - 1;
  control_points.col(last - 2) = terminal_mean - interval * velocity;
  control_points.col(last - 1) = position - scaled_acceleration / 6.0;
  control_points.col(last) = terminal_mean + interval * velocity;
  return true;
}

inline bool enforceCubicTerminalStateTrajectory(
    UniformBspline &trajectory,
    const Eigen::Vector3d &position,
    const Eigen::Vector3d &velocity,
    const Eigen::Vector3d &acceleration)
{
  Eigen::MatrixXd control_points = trajectory.getControlPoint();
  const double interval = trajectory.getInterval();
  const Eigen::VectorXd knots = trajectory.getKnot();
  if (control_points.rows() != 3 || control_points.cols() < 3 ||
      !std::isfinite(interval) || interval <= 0.0 ||
      !position.allFinite() || !velocity.allFinite() ||
      !acceleration.allFinite())
  {
    return false;
  }

  auto evaluate_terminal_state = [&](const Eigen::MatrixXd &points,
                                     Eigen::Vector3d &terminal_position,
                                     Eigen::Vector3d &terminal_velocity,
                                     Eigen::Vector3d &terminal_acceleration) {
    UniformBspline candidate(points, 3, interval);
    candidate.setKnot(knots);
    const double duration = candidate.getTimeSum();
    if (!std::isfinite(duration) || duration <= 0.0)
      return false;

    UniformBspline velocity_spline = candidate.getDerivative();
    UniformBspline acceleration_spline = velocity_spline.getDerivative();
    terminal_position = candidate.evaluateDeBoorT(duration);
    terminal_velocity = velocity_spline.evaluateDeBoorT(duration);
    terminal_acceleration = acceleration_spline.evaluateDeBoorT(duration);
    return terminal_position.allFinite() && terminal_velocity.allFinite() &&
           terminal_acceleration.allFinite();
  };

  const int first_terminal = control_points.cols() - 3;
  Eigen::MatrixXd base_points = control_points;
  base_points.rightCols(3).setZero();
  Eigen::Vector3d base_position, base_velocity, base_acceleration;
  if (!evaluate_terminal_state(
          base_points, base_position, base_velocity, base_acceleration))
  {
    return false;
  }

  Eigen::Matrix3d terminal_basis;
  for (int i = 0; i < 3; ++i)
  {
    Eigen::MatrixXd basis_points = Eigen::MatrixXd::Zero(
        control_points.rows(), control_points.cols());
    basis_points(0, first_terminal + i) = 1.0;
    Eigen::Vector3d basis_position, basis_velocity, basis_acceleration;
    if (!evaluate_terminal_state(
            basis_points, basis_position, basis_velocity, basis_acceleration))
    {
      return false;
    }
    terminal_basis(0, i) = basis_position.x();
    terminal_basis(1, i) = basis_velocity.x();
    terminal_basis(2, i) = basis_acceleration.x();
  }

  Eigen::FullPivLU<Eigen::Matrix3d> solver(terminal_basis);
  if (!solver.isInvertible())
    return false;

  for (int axis = 0; axis < 3; ++axis)
  {
    const Eigen::Vector3d requested(
        position(axis) - base_position(axis),
        velocity(axis) - base_velocity(axis),
        acceleration(axis) - base_acceleration(axis));
    const Eigen::Vector3d terminal_points = solver.solve(requested);
    if (!terminal_points.allFinite())
      return false;
    control_points.block(axis, first_terminal, 1, 3) = terminal_points.transpose();
  }

  trajectory.setUniformBspline(control_points, 3, interval);
  trajectory.setKnot(knots);
  return true;
}

inline bool lengthenAndRestoreCubicTerminalState(
    UniformBspline &trajectory,
    const double ratio,
    const Eigen::Vector3d &position,
    const Eigen::Vector3d &velocity,
    const Eigen::Vector3d &acceleration)
{
  if (!std::isfinite(ratio) || ratio <= 1.0)
    return false;

  trajectory.lengthenTime(ratio);
  return enforceCubicTerminalStateTrajectory(
      trajectory, position, velocity, acceleration);
}

} // namespace ego_planner

#endif
