#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/kdtree/kdtree_flann.h>

#include "fast_lio_global_localization/static_map.hpp"
#include "fast_lio_global_localization/types.hpp"

namespace fast_lio_global_localization {

struct RegistrationConfig {
  int max_iterations = 15;
  int nearest_neighbors = 5;
  int max_source_points = 3000;
  double max_correspondence_distance_m = 0.35;
  double max_plane_residual_m = 0.20;
  double max_plane_eigen_ratio = 0.05;
  double min_plane_spread_ratio = 0.05;
  double huber_delta_m = 0.08;
  double damping = 1e-4;
  double convergence_translation_m = 1e-4;
  double convergence_yaw_rad = 1e-4;
  double yaw_scale_m_per_rad = 1.0;
};

class FourDofRegistration {
 public:
  bool setTarget(const PointCloud::ConstPtr& target, std::string* reason);

  RegistrationResult evaluate(const PointCloud::ConstPtr& source_body,
                              const Eigen::Isometry3d& camera_init_to_body,
                              const Transform4D& candidate,
                              const RegistrationConfig& config) const;

  RegistrationResult align(const PointCloud::ConstPtr& source_body,
                           const Eigen::Isometry3d& camera_init_to_body,
                           const Transform4D& initial,
                           const RegistrationConfig& config) const;

 private:
  struct Linearization {
    Eigen::Matrix4d hessian = Eigen::Matrix4d::Zero();
    Eigen::Vector4d gradient = Eigen::Vector4d::Zero();
    double squared_error = 0.0;
    int inliers = 0;
    int considered = 0;
  };

  Linearization linearize(const PointCloud::ConstPtr& source_body,
                          const Eigen::Isometry3d& camera_init_to_body,
                          const Transform4D& transform,
                          const RegistrationConfig& config) const;
  static void fillMetrics(const Linearization& linearization,
                          const RegistrationConfig& config,
                          RegistrationResult* result);

  PointCloud::ConstPtr target_;
  pcl::KdTreeFLANN<PointT> kdtree_;
};

}  // namespace fast_lio_global_localization
