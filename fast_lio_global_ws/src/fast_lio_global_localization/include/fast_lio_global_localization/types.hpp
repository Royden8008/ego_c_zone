#pragma once

#include <cmath>
#include <limits>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace fast_lio_global_localization {

inline double normalizeAngle(double angle) {
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}

struct Transform4D {
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  double yaw = 0.0;

  Eigen::Isometry3d isometry() const {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    transform.translation() = translation;
    return transform;
  }

  bool finite() const {
    return translation.allFinite() && std::isfinite(yaw);
  }
};

inline double translationDistance(const Transform4D& lhs, const Transform4D& rhs) {
  return (lhs.translation - rhs.translation).norm();
}

inline double yawDistance(const Transform4D& lhs, const Transform4D& rhs) {
  return std::abs(normalizeAngle(lhs.yaw - rhs.yaw));
}

inline Eigen::Isometry3d composeMapToBody(
    const Transform4D& map_to_local,
    const Eigen::Isometry3d& local_to_body) {
  return map_to_local.isometry() * local_to_body;
}

struct RegistrationResult {
  bool converged = false;
  Transform4D transform;
  double rmse = std::numeric_limits<double>::infinity();
  int inliers = 0;
  int considered_points = 0;
  double inlier_ratio = 0.0;
  double min_hessian_eigenvalue = 0.0;
  double max_hessian_eigenvalue = 0.0;
  double hessian_condition = std::numeric_limits<double>::infinity();
  int iterations = 0;
  double duration_ms = 0.0;
  std::string message;
  Eigen::Matrix4d normalized_hessian = Eigen::Matrix4d::Zero();
  Eigen::Matrix4d covariance = Eigen::Matrix4d::Constant(
      std::numeric_limits<double>::quiet_NaN());
  bool covariance_valid = false;
};

}  // namespace fast_lio_global_localization
