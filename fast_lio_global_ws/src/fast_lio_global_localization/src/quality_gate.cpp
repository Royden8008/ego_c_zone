#include "fast_lio_global_localization/quality_gate.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace fast_lio_global_localization {

QualityGate::QualityGate(const QualityGateConfig& config) : config_(config) {
  if (config_.min_inliers < 1 || config_.min_inlier_ratio < 0.0 ||
      config_.min_inlier_ratio > 1.0 || config_.max_rmse_m <= 0.0 ||
      config_.required_consecutive < 1 || config_.relocalization_trigger_rejections < 1 ||
      config_.relocalization_required_consecutive < 1) {
    throw std::invalid_argument("invalid quality gate configuration");
  }
  if (config_.allow_relaxed_inlier_ratio &&
      (config_.relaxed_min_inlier_ratio < 0.0 ||
       config_.relaxed_min_inlier_ratio >= config_.min_inlier_ratio ||
       config_.relaxed_min_inliers < config_.min_inliers ||
       config_.relaxed_max_rmse_m <= 0.0 ||
       config_.relaxed_min_hessian_eigenvalue <= 0.0 ||
       config_.relaxed_max_hessian_condition <= 1.0)) {
    throw std::invalid_argument("invalid relaxed quality gate configuration");
  }
}

GateDecision QualityGate::evaluate(const RegistrationResult& result) {
  GateDecision decision;
  decision.has_valid_accepted_transform = has_accepted_;
  decision.relocalizing = relocalizing_;
  auto reject = [&](const std::string& reason) {
    has_pending_ = false;
    consecutive_ = 0;
    if (has_accepted_) {
      ++consecutive_rejections_;
      if (consecutive_rejections_ >=
          std::max(1, config_.relocalization_trigger_rejections)) {
        relocalizing_ = true;
      }
    }
    decision.has_valid_accepted_transform = has_accepted_;
    decision.relocalizing = relocalizing_;
    decision.consecutive_rejections = consecutive_rejections_;
    if (relocalizing_) {
      decision.reason = "relocalizing; holding last accepted transform: " + reason;
    } else {
      decision.reason = has_accepted_ ? "tracking rejected; holding last accepted transform: " + reason
                                      : reason;
    }
    return decision;
  };

  if (!result.converged || !result.transform.finite()) return reject("registration did not converge");
  if (!std::isfinite(result.rmse) || result.rmse > config_.max_rmse_m) return reject("RMSE exceeds limit");
  if (result.inliers < config_.min_inliers) return reject("inlier count below limit");
  if (!std::isfinite(result.inlier_ratio)) return reject("inlier ratio is not finite");
  if (result.inlier_ratio < config_.min_inlier_ratio) {
    const bool relaxed_quality =
        config_.allow_relaxed_inlier_ratio &&
        result.inlier_ratio >= config_.relaxed_min_inlier_ratio &&
        result.inliers >= config_.relaxed_min_inliers &&
        result.rmse <= config_.relaxed_max_rmse_m &&
        result.min_hessian_eigenvalue >= config_.relaxed_min_hessian_eigenvalue &&
        result.hessian_condition <= config_.relaxed_max_hessian_condition;
    if (!relaxed_quality) return reject("inlier ratio below limit");
    decision.relaxed_quality = true;
  }
  if (!std::isfinite(result.hessian_condition) ||
      result.hessian_condition > config_.max_hessian_condition) {
    return reject("registration Hessian condition exceeds limit");
  }
  if (result.min_hessian_eigenvalue < config_.min_hessian_eigenvalue) {
    return reject("registration is geometrically degenerate");
  }
  decision.qualified = true;
  const bool translation_step_ok =
      !has_accepted_ ||
      translationDistance(result.transform, accepted_) <= config_.max_tracking_translation_step_m;
  const bool yaw_step_ok =
      !has_accepted_ || yawDistance(result.transform, accepted_) <= config_.max_tracking_yaw_step_rad;
  if (has_accepted_ && !relocalizing_ && translation_step_ok && yaw_step_ok) {
    accepted_ = result.transform;
    decision.accepted_updated_this_frame = true;
    decision.has_valid_accepted_transform = true;
    decision.reason = decision.relaxed_quality ? "tracking update accepted by combined quality gate"
                                               : "tracking update accepted";
    has_pending_ = false;
    consecutive_ = 0;
    consecutive_rejections_ = 0;
    return decision;
  }

  if (has_accepted_ && !translation_step_ok) relocalizing_ = true;
  if (has_accepted_ && !yaw_step_ok) relocalizing_ = true;
  decision.relocalizing = relocalizing_;

  if (!has_pending_ ||
      translationDistance(result.transform, pending_) > config_.consistency_translation_m ||
      yawDistance(result.transform, pending_) > config_.consistency_yaw_rad) {
    pending_ = result.transform;
    has_pending_ = true;
    consecutive_ = 1;
  } else {
    pending_ = result.transform;
    ++consecutive_;
  }
  decision.consecutive = consecutive_;

  const int required = relocalizing_
                           ? std::max(1, config_.relocalization_required_consecutive)
                           : std::max(1, config_.required_consecutive);
  if (consecutive_ >= required) {
    accepted_ = result.transform;
    has_accepted_ = true;
    decision.accepted_updated_this_frame = true;
    decision.has_valid_accepted_transform = true;
    decision.reason = relocalizing_ ? "relocalized after consecutive consistency checks"
                                    : "accepted after consecutive consistency checks";
    has_pending_ = false;
    consecutive_ = 0;
    consecutive_rejections_ = 0;
    relocalizing_ = false;
    decision.relocalizing = false;
  } else {
    std::ostringstream stream;
    stream << (relocalizing_ ? "relocalizing" : "qualified")
           << "; waiting for consistency " << consecutive_ << "/" << required;
    if (decision.relaxed_quality) stream << " (combined quality gate)";
    decision.reason = stream.str();
  }
  decision.consecutive_rejections = consecutive_rejections_;
  return decision;
}

bool QualityGate::hasAccepted() const { return has_accepted_; }

bool QualityGate::isRelocalizing() const { return relocalizing_; }

const Transform4D& QualityGate::acceptedTransform() const { return accepted_; }

void QualityGate::reset() {
  has_pending_ = false;
  consecutive_ = 0;
  has_accepted_ = false;
  accepted_ = Transform4D();
  relocalizing_ = false;
  consecutive_rejections_ = 0;
}

}  // namespace fast_lio_global_localization
