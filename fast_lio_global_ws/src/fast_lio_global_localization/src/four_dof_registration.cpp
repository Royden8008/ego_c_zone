#include "fast_lio_global_localization/four_dof_registration.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Eigenvalues>

namespace fast_lio_global_localization {

bool FourDofRegistration::setTarget(const PointCloud::ConstPtr& target, std::string* reason) {
  if (!target || target->size() < 10) {
    if (reason) *reason = "registration target has fewer than 10 points";
    return false;
  }
  target_ = target;
  kdtree_.setInputCloud(target_);
  return true;
}

FourDofRegistration::Linearization FourDofRegistration::linearize(
    const PointCloud::ConstPtr& source_body, const Eigen::Isometry3d& camera_init_to_body,
    const Transform4D& transform, const RegistrationConfig& config) const {
  Linearization output;
  if (!source_body || source_body->empty() || !target_ || target_->empty()) return output;

  const Eigen::Matrix3d rotation_map_camera =
      Eigen::AngleAxisd(transform.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const int stride = std::max<int>(1, static_cast<int>(source_body->size()) /
                                         std::max(1, config.max_source_points));
  const double max_distance_sq = config.max_correspondence_distance_m *
                                 config.max_correspondence_distance_m;
  const int nearest_count = std::max(3, config.nearest_neighbors);
  std::vector<int> nearest_indices(static_cast<std::size_t>(nearest_count));
  std::vector<float> nearest_distances(static_cast<std::size_t>(nearest_count));

  for (std::size_t index = 0; index < source_body->size(); index += static_cast<std::size_t>(stride)) {
    const PointT& point = source_body->points[index];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    ++output.considered;

    const Eigen::Vector3d point_body(point.x, point.y, point.z);
    const Eigen::Vector3d point_camera = camera_init_to_body * point_body;
    const Eigen::Vector3d rotated_camera = rotation_map_camera * point_camera;
    const Eigen::Vector3d point_map = rotated_camera + transform.translation;

    PointT query;
    query.x = static_cast<float>(point_map.x());
    query.y = static_cast<float>(point_map.y());
    query.z = static_cast<float>(point_map.z());
    query.intensity = 0.0F;
    if (kdtree_.nearestKSearch(query, nearest_count, nearest_indices, nearest_distances) != nearest_count ||
        nearest_distances.back() > max_distance_sq) {
      continue;
    }

    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const int nearest_index : nearest_indices) {
      const PointT& neighbor = target_->points[static_cast<std::size_t>(nearest_index)];
      centroid += Eigen::Vector3d(neighbor.x, neighbor.y, neighbor.z);
    }
    centroid /= static_cast<double>(nearest_count);

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const int nearest_index : nearest_indices) {
      const PointT& neighbor = target_->points[static_cast<std::size_t>(nearest_index)];
      const Eigen::Vector3d centered = Eigen::Vector3d(neighbor.x, neighbor.y, neighbor.z) - centroid;
      covariance.noalias() += centered * centered.transpose();
    }
    covariance /= static_cast<double>(nearest_count);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(covariance);
    if (eigen_solver.info() != Eigen::Success) continue;
    const Eigen::Vector3d eigenvalues = eigen_solver.eigenvalues();
    const double eigen_sum = eigenvalues.sum();
    if (!(eigen_sum > 1e-12) || !(eigenvalues.z() > 1e-12) ||
        eigenvalues.x() / eigen_sum > config.max_plane_eigen_ratio ||
        eigenvalues.y() / eigenvalues.z() < config.min_plane_spread_ratio) {
      continue;
    }

    Eigen::Vector3d normal = eigen_solver.eigenvectors().col(0);
    const double residual = normal.dot(point_map - centroid);
    if (std::abs(residual) > config.max_plane_residual_m) continue;

    const Eigen::Vector3d derivative_yaw(-rotated_camera.y(), rotated_camera.x(), 0.0);
    Eigen::Vector4d jacobian;
    jacobian << normal.x(), normal.y(), normal.z(), normal.dot(derivative_yaw);
    double weight = 1.0;
    if (config.huber_delta_m > 0.0 && std::abs(residual) > config.huber_delta_m) {
      weight = config.huber_delta_m / std::abs(residual);
    }
    output.hessian.noalias() += weight * jacobian * jacobian.transpose();
    output.gradient.noalias() += weight * jacobian * residual;
    output.squared_error += residual * residual;
    ++output.inliers;
  }
  return output;
}

void FourDofRegistration::fillMetrics(const Linearization& linearization,
                                      const RegistrationConfig& config,
                                      RegistrationResult* result) {
  result->inliers = linearization.inliers;
  result->considered_points = linearization.considered;
  result->inlier_ratio = linearization.considered > 0
                             ? static_cast<double>(linearization.inliers) /
                                   static_cast<double>(linearization.considered)
                             : 0.0;
  result->rmse = linearization.inliers > 0
                     ? std::sqrt(linearization.squared_error /
                                 static_cast<double>(linearization.inliers))
                     : std::numeric_limits<double>::infinity();

  const double yaw_scale = std::max(1e-6, config.yaw_scale_m_per_rad);
  Eigen::Matrix4d parameter_scale = Eigen::Matrix4d::Identity();
  parameter_scale(3, 3) = 1.0 / yaw_scale;
  result->normalized_hessian =
      parameter_scale.transpose() * linearization.hessian * parameter_scale;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eigen_solver(result->normalized_hessian);
  if (eigen_solver.info() == Eigen::Success) {
    result->min_hessian_eigenvalue = eigen_solver.eigenvalues().minCoeff();
    result->max_hessian_eigenvalue = eigen_solver.eigenvalues().maxCoeff();
    result->hessian_condition = result->min_hessian_eigenvalue > 1e-12
                                    ? result->max_hessian_eigenvalue /
                                          result->min_hessian_eigenvalue
                                    : std::numeric_limits<double>::infinity();
  }

  result->covariance_valid = false;
  result->covariance.setConstant(std::numeric_limits<double>::quiet_NaN());
  if (linearization.inliers <= 4) return;

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> raw_solver(linearization.hessian);
  if (raw_solver.info() != Eigen::Success ||
      raw_solver.eigenvalues().minCoeff() <= 1e-12) {
    return;
  }
  const double residual_variance =
      linearization.squared_error / static_cast<double>(linearization.inliers - 4);
  if (!std::isfinite(residual_variance) || residual_variance < 0.0) return;

  result->covariance = residual_variance * raw_solver.eigenvalues()
                                              .cwiseInverse()
                                              .asDiagonal();
  result->covariance = raw_solver.eigenvectors() * result->covariance *
                       raw_solver.eigenvectors().transpose();
  result->covariance = 0.5 * (result->covariance + result->covariance.transpose());
  result->covariance_valid = result->covariance.allFinite();
}

RegistrationResult FourDofRegistration::evaluate(
    const PointCloud::ConstPtr& source_body, const Eigen::Isometry3d& camera_init_to_body,
    const Transform4D& candidate, const RegistrationConfig& config) const {
  RegistrationResult result;
  result.transform = candidate;
  if (!candidate.finite()) {
    result.message = "candidate transform is not finite";
    return result;
  }
  const Linearization linearization = linearize(source_body, camera_init_to_body, candidate, config);
  fillMetrics(linearization, config, &result);
  result.converged = result.inliers >= 4 && std::isfinite(result.rmse);
  result.message = result.converged ? "candidate evaluated" : "insufficient valid plane correspondences";
  return result;
}

RegistrationResult FourDofRegistration::align(
    const PointCloud::ConstPtr& source_body, const Eigen::Isometry3d& camera_init_to_body,
    const Transform4D& initial, const RegistrationConfig& config) const {
  const auto start = std::chrono::steady_clock::now();
  RegistrationResult result;
  result.transform = initial;
  if (!source_body || source_body->empty() || !target_ || target_->empty()) {
    result.message = "registration source or target is empty";
    return result;
  }
  if (!initial.finite()) {
    result.message = "initial transform is not finite";
    return result;
  }

  Transform4D estimate = initial;
  bool solved_once = false;
  for (int iteration = 0; iteration < config.max_iterations; ++iteration) {
    const Linearization linearization = linearize(source_body, camera_init_to_body, estimate, config);
    result.iterations = iteration + 1;
    if (linearization.inliers < 4) {
      result.message = "insufficient valid plane correspondences";
      break;
    }

    Eigen::Matrix4d damped_hessian = linearization.hessian;
    damped_hessian.diagonal().array() += config.damping;
    const Eigen::LDLT<Eigen::Matrix4d> decomposition(damped_hessian);
    if (decomposition.info() != Eigen::Success) {
      result.message = "failed to decompose registration Hessian";
      break;
    }
    const Eigen::Vector4d delta = decomposition.solve(-linearization.gradient);
    if (!delta.allFinite()) {
      result.message = "registration update is not finite";
      break;
    }

    estimate.translation += delta.head<3>();
    estimate.yaw = normalizeAngle(estimate.yaw + delta.w());
    solved_once = true;
    if (delta.head<3>().norm() <= config.convergence_translation_m &&
        std::abs(delta.w()) <= config.convergence_yaw_rad) {
      result.message = "registration converged";
      break;
    }
  }

  result.transform = estimate;
  const Linearization final_linearization = linearize(source_body, camera_init_to_body, estimate, config);
  fillMetrics(final_linearization, config, &result);
  result.converged = solved_once && result.inliers >= 4 && std::isfinite(result.rmse);
  if (result.message.empty()) {
    result.message = result.converged ? "registration reached iteration limit" : "registration failed";
  }
  result.duration_ms = std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - start)
                           .count();
  return result;
}

}  // namespace fast_lio_global_localization
