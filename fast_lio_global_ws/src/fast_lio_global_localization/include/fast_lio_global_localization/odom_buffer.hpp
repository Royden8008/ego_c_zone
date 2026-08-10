#pragma once

#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nav_msgs/Odometry.h>
#include <ros/time.h>

namespace fast_lio_global_localization {

struct OdomLookupResult {
  Eigen::Isometry3d camera_init_to_body = Eigen::Isometry3d::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  bool velocity_valid = false;
  bool exact_stamp_match = false;
  double nearest_stamp_error_s = 0.0;
  double interpolation_interval_s = 0.0;
  std::string frame_id;
  std::string child_frame_id;
  std::uint64_t epoch = 0;
};

enum class OdomAddEvent {
  NONE,
  INVALID_INPUT,
  TIME_ROLLBACK,
  FRAME_CHANGED,
  INPUT_GAP,
  POSE_DISCONTINUITY,
};

struct OdomAddResult {
  bool accepted = false;
  bool reset_required = false;
  OdomAddEvent event = OdomAddEvent::NONE;
  std::string reason;
  std::uint64_t epoch = 0;
};

class OdomBuffer {
 public:
  OdomBuffer(double buffer_duration_s, double exact_tolerance_s, double max_interpolation_gap_s,
             double reset_timestamp_gap_s = 1.0,
             double reset_translation_step_m = 0.75,
             double reset_rotation_step_rad = 0.5235987756);

  OdomAddResult add(const nav_msgs::OdometryConstPtr& odom);
  bool lookup(const ros::Time& stamp, OdomLookupResult* result, std::string* reason) const;
  std::uint64_t resetEpoch();
  std::uint64_t epoch() const;
  std::size_t size() const;

 private:
  static bool odomFinite(const nav_msgs::Odometry& odom);
  static Eigen::Isometry3d poseToIsometry(const geometry_msgs::Pose& pose);
  static bool velocityFinite(const geometry_msgs::Vector3& velocity);

  double buffer_duration_s_;
  double exact_tolerance_s_;
  double max_interpolation_gap_s_;
  double reset_timestamp_gap_s_;
  double reset_translation_step_m_;
  double reset_rotation_step_rad_;
  mutable std::mutex mutex_;
  std::deque<nav_msgs::OdometryConstPtr> buffer_;
  std::uint64_t epoch_ = 0;
};

}  // namespace fast_lio_global_localization
