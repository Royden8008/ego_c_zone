#pragma once

#include <string>

#include "fast_lio_global_localization/types.hpp"

namespace fast_lio_global_localization {

struct QualityGateConfig {
  int min_inliers = 100;
  double min_inlier_ratio = 0.20;
  bool allow_relaxed_inlier_ratio = false;
  double relaxed_min_inlier_ratio = 0.16;
  int relaxed_min_inliers = 500;
  double relaxed_max_rmse_m = 0.04;
  double relaxed_min_hessian_eigenvalue = 20.0;
  double relaxed_max_hessian_condition = 200.0;
  double max_rmse_m = 0.12;
  double min_hessian_eigenvalue = 1e-4;
  double max_hessian_condition = 1e8;
  double max_tracking_translation_step_m = 0.15;
  double max_tracking_yaw_step_rad = 0.0872664626;
  double consistency_translation_m = 0.08;
  double consistency_yaw_rad = 0.0523598776;
  int required_consecutive = 3;
  int relocalization_trigger_rejections = 5;
  int relocalization_required_consecutive = 3;
};

struct GateDecision {
  bool qualified = false;
  bool accepted_updated_this_frame = false;
  bool has_valid_accepted_transform = false;
  bool relaxed_quality = false;
  bool relocalizing = false;
  int consecutive = 0;
  int consecutive_rejections = 0;
  std::string reason;
};

class QualityGate {
 public:
  explicit QualityGate(const QualityGateConfig& config);

  GateDecision evaluate(const RegistrationResult& result);
  bool hasAccepted() const;
  bool isRelocalizing() const;
  const Transform4D& acceptedTransform() const;
  void reset();

 private:
  QualityGateConfig config_;
  bool has_pending_ = false;
  Transform4D pending_;
  int consecutive_ = 0;
  bool has_accepted_ = false;
  Transform4D accepted_;
  bool relocalizing_ = false;
  int consecutive_rejections_ = 0;
};

}  // namespace fast_lio_global_localization
