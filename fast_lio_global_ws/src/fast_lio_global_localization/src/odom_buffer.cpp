#include "fast_lio_global_localization/odom_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fast_lio_global_localization {

OdomBuffer::OdomBuffer(double buffer_duration_s, double exact_tolerance_s,
                       double max_interpolation_gap_s, double reset_timestamp_gap_s,
                       double reset_translation_step_m, double reset_rotation_step_rad)
    : buffer_duration_s_(buffer_duration_s),
      exact_tolerance_s_(exact_tolerance_s),
      max_interpolation_gap_s_(max_interpolation_gap_s),
      reset_timestamp_gap_s_(reset_timestamp_gap_s),
      reset_translation_step_m_(reset_translation_step_m),
      reset_rotation_step_rad_(reset_rotation_step_rad) {}

bool OdomBuffer::velocityFinite(const geometry_msgs::Vector3& velocity) {
  return std::isfinite(velocity.x) && std::isfinite(velocity.y) && std::isfinite(velocity.z);
}

bool OdomBuffer::odomFinite(const nav_msgs::Odometry& odom) {
  const auto& position = odom.pose.pose.position;
  const auto& orientation = odom.pose.pose.orientation;
  if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z) ||
      !std::isfinite(orientation.x) || !std::isfinite(orientation.y) ||
      !std::isfinite(orientation.z) || !std::isfinite(orientation.w)) {
    return false;
  }
  const double norm = std::sqrt(orientation.x * orientation.x + orientation.y * orientation.y +
                                orientation.z * orientation.z + orientation.w * orientation.w);
  return norm > 1e-6 && std::abs(norm - 1.0) < 0.05;
}

Eigen::Isometry3d OdomBuffer::poseToIsometry(const geometry_msgs::Pose& pose) {
  Eigen::Quaterniond quaternion(pose.orientation.w, pose.orientation.x,
                               pose.orientation.y, pose.orientation.z);
  quaternion.normalize();
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = quaternion.toRotationMatrix();
  transform.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  return transform;
}

OdomAddResult OdomBuffer::add(const nav_msgs::OdometryConstPtr& odom) {
  OdomAddResult result;
  if (!odom || odom->header.stamp.isZero() || !odomFinite(*odom)) {
    result.event = OdomAddEvent::INVALID_INPUT;
    result.reason = "odometry message is null, unstamped, or non-finite";
    return result;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (!buffer_.empty()) {
    const nav_msgs::OdometryConstPtr& previous = buffer_.back();
    const double stamp_delta = (odom->header.stamp - previous->header.stamp).toSec();
    if (stamp_delta < 0.0) {
      result.event = OdomAddEvent::TIME_ROLLBACK;
      result.reason = "odometry timestamp moved backwards";
    } else if (odom->header.frame_id != previous->header.frame_id ||
               odom->child_frame_id != previous->child_frame_id) {
      result.event = OdomAddEvent::FRAME_CHANGED;
      result.reason = "odometry frame identifiers changed";
    } else if (reset_timestamp_gap_s_ > 0.0 && stamp_delta > reset_timestamp_gap_s_) {
      result.event = OdomAddEvent::INPUT_GAP;
      result.reason = "odometry timestamp gap exceeds reset threshold";
    } else if (stamp_delta > 0.0) {
      const Eigen::Isometry3d previous_pose = poseToIsometry(previous->pose.pose);
      const Eigen::Isometry3d current_pose = poseToIsometry(odom->pose.pose);
      const double translation_step =
          (current_pose.translation() - previous_pose.translation()).norm();
      const Eigen::Matrix3d relative_rotation =
          previous_pose.linear().transpose() * current_pose.linear();
      const double rotation_step = Eigen::AngleAxisd(relative_rotation).angle();
      if ((reset_translation_step_m_ > 0.0 && translation_step > reset_translation_step_m_) ||
          (reset_rotation_step_rad_ > 0.0 && rotation_step > reset_rotation_step_rad_)) {
        result.event = OdomAddEvent::POSE_DISCONTINUITY;
        result.reason = "odometry pose step exceeds reset threshold";
      }
    }
  }

  if (result.event != OdomAddEvent::NONE) {
    buffer_.clear();
    ++epoch_;
    result.reset_required = true;
  }
  if (!buffer_.empty() && odom->header.stamp == buffer_.back()->header.stamp) {
    buffer_.back() = odom;
  } else {
    buffer_.push_back(odom);
  }

  const ros::Time newest = buffer_.back()->header.stamp;
  while (!buffer_.empty() && (newest - buffer_.front()->header.stamp).toSec() > buffer_duration_s_) {
    buffer_.pop_front();
  }
  result.accepted = true;
  result.epoch = epoch_;
  return result;
}

bool OdomBuffer::lookup(const ros::Time& stamp, OdomLookupResult* result, std::string* reason) const {
  if (!result) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  if (buffer_.empty()) {
    if (reason) *reason = "odometry buffer is empty";
    return false;
  }
  result->epoch = epoch_;

  const auto upper = std::lower_bound(
      buffer_.begin(), buffer_.end(), stamp,
      [](const nav_msgs::OdometryConstPtr& odom, const ros::Time& target) {
        return odom->header.stamp < target;
      });

  auto fill_exact = [&](const nav_msgs::OdometryConstPtr& odom, double error) {
    result->camera_init_to_body = poseToIsometry(odom->pose.pose);
    const auto& velocity = odom->twist.twist.linear;
    result->velocity = Eigen::Vector3d(velocity.x, velocity.y, velocity.z);
    result->velocity_valid = velocityFinite(velocity);
    result->exact_stamp_match = true;
    result->nearest_stamp_error_s = error;
    result->interpolation_interval_s = 0.0;
    result->frame_id = odom->header.frame_id;
    result->child_frame_id = odom->child_frame_id;
  };

  if (upper != buffer_.end()) {
    const double error = std::abs(((*upper)->header.stamp - stamp).toSec());
    if (error <= exact_tolerance_s_) {
      fill_exact(*upper, error);
      return true;
    }
  }
  if (upper != buffer_.begin()) {
    const auto previous = std::prev(upper);
    const double error = std::abs(((*previous)->header.stamp - stamp).toSec());
    if (error <= exact_tolerance_s_) {
      fill_exact(*previous, error);
      return true;
    }
  }

  if (upper == buffer_.begin() || upper == buffer_.end()) {
    if (reason) *reason = "point-cloud stamp is outside the odometry buffer; extrapolation is disabled";
    return false;
  }

  const auto before = std::prev(upper);
  const double interval = ((*upper)->header.stamp - (*before)->header.stamp).toSec();
  if (!(interval > 0.0) || interval > max_interpolation_gap_s_) {
    if (reason) *reason = "odometry interpolation interval exceeds the configured limit";
    return false;
  }

  const double alpha = (stamp - (*before)->header.stamp).toSec() / interval;
  if (alpha < 0.0 || alpha > 1.0) {
    if (reason) *reason = "invalid odometry interpolation ratio";
    return false;
  }

  const auto& pose0 = (*before)->pose.pose;
  const auto& pose1 = (*upper)->pose.pose;
  Eigen::Quaterniond q0(pose0.orientation.w, pose0.orientation.x,
                        pose0.orientation.y, pose0.orientation.z);
  Eigen::Quaterniond q1(pose1.orientation.w, pose1.orientation.x,
                        pose1.orientation.y, pose1.orientation.z);
  q0.normalize();
  q1.normalize();
  if (q0.dot(q1) < 0.0) q1.coeffs() *= -1.0;

  result->camera_init_to_body = Eigen::Isometry3d::Identity();
  result->camera_init_to_body.linear() = q0.slerp(alpha, q1).normalized().toRotationMatrix();
  const Eigen::Vector3d p0(pose0.position.x, pose0.position.y, pose0.position.z);
  const Eigen::Vector3d p1(pose1.position.x, pose1.position.y, pose1.position.z);
  result->camera_init_to_body.translation() = (1.0 - alpha) * p0 + alpha * p1;

  const auto& velocity0 = (*before)->twist.twist.linear;
  const auto& velocity1 = (*upper)->twist.twist.linear;
  result->velocity_valid = velocityFinite(velocity0) && velocityFinite(velocity1);
  if (result->velocity_valid) {
    result->velocity = (1.0 - alpha) * Eigen::Vector3d(velocity0.x, velocity0.y, velocity0.z) +
                       alpha * Eigen::Vector3d(velocity1.x, velocity1.y, velocity1.z);
  } else {
    result->velocity.setConstant(std::numeric_limits<double>::quiet_NaN());
  }
  result->exact_stamp_match = false;
  result->nearest_stamp_error_s =
      std::min((stamp - (*before)->header.stamp).toSec(), ((*upper)->header.stamp - stamp).toSec());
  result->interpolation_interval_s = interval;
  result->frame_id = (*before)->header.frame_id;
  result->child_frame_id = (*before)->child_frame_id;
  return true;
}

std::uint64_t OdomBuffer::resetEpoch() {
  std::lock_guard<std::mutex> lock(mutex_);
  buffer_.clear();
  return ++epoch_;
}

std::uint64_t OdomBuffer::epoch() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return epoch_;
}

std::size_t OdomBuffer::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return buffer_.size();
}

}  // namespace fast_lio_global_localization
