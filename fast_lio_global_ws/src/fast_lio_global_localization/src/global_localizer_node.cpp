#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <ctime>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <XmlRpcValue.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/transform_broadcaster.h>

#include "fast_lio_global_localization/four_dof_registration.hpp"
#include "fast_lio_global_localization/map_calibration.hpp"
#include "fast_lio_global_localization/odom_buffer.hpp"
#include "fast_lio_global_localization/quality_gate.hpp"
#include "fast_lio_global_localization/static_map.hpp"
#include "fast_lio_global_localization/types.hpp"

namespace fast_lio_global_localization {
namespace {

constexpr double kPi = 3.14159265358979323846;

double degreesToRadians(double degrees) { return degrees * kPi / 180.0; }

std::string toString(double value, int precision = 6) {
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(precision) << value;
  return stream.str();
}

diagnostic_msgs::KeyValue keyValue(const std::string& key, const std::string& value) {
  diagnostic_msgs::KeyValue output;
  output.key = key;
  output.value = value;
  return output;
}

PointCloud::Ptr voxelized(const PointCloud::ConstPtr& input, double leaf_size_m) {
  PointCloud::Ptr output(new PointCloud);
  if (!input || input->empty() || leaf_size_m <= 0.0) return output;
  pcl::VoxelGrid<PointT> voxel;
  voxel.setInputCloud(input);
  voxel.setLeafSize(static_cast<float>(leaf_size_m), static_cast<float>(leaf_size_m),
                    static_cast<float>(leaf_size_m));
  voxel.filter(*output);
  return output;
}

std::vector<double> offsets(double range, double step) {
  if (range <= 1e-9) return {0.0};
  if (step <= 1e-9) step = range;
  std::vector<double> values;
  const int count = std::max(1, static_cast<int>(std::ceil(range / step)));
  for (int index = -count; index <= count; ++index) {
    values.push_back(static_cast<double>(index) * range / static_cast<double>(count));
  }
  return values;
}

}  // namespace

class GlobalLocalizerNode {
 public:
  GlobalLocalizerNode() : nh_(), pnh_("~") {
    loadParameters();
    odom_buffer_.reset(new OdomBuffer(odom_buffer_duration_s_, exact_stamp_tolerance_s_,
                                      max_interpolation_gap_s_, odom_reset_timestamp_gap_s_,
                                      odom_reset_translation_step_m_,
                                      odom_reset_rotation_step_rad_));

    Eigen::Isometry3d registration_from_raw_map = Eigen::Isometry3d::Identity();
    output_frame_ = map_frame_;
    if (calibration_enabled_) {
      std::string calibration_error;
      if (!map_calibration_.load(calibration_path_, expected_map_id_, map_frame_,
                                 &calibration_error)) {
        throw std::runtime_error(calibration_error);
      }
      registration_from_raw_map = map_calibration_.field_from_map;
      output_frame_ = map_calibration_.field_frame;
    }

    std::string map_error;
    if (!static_map_.load(map_path_, map_metadata_path_, expected_map_id_, map_frame_,
                          coarse_map_voxel_m_, fine_map_voxel_m_,
                          exclusion_boxes_, registration_from_raw_map, &map_error)) {
      throw std::runtime_error(map_error);
    }
    if (calibration_enabled_ &&
        map_calibration_.pcd_sha256 != static_map_.metadata().pcd_sha256) {
      throw std::runtime_error("calibration PCD SHA256 does not match map metadata");
    }
    ROS_WARN_STREAM("Global localization map loaded: raw=" << static_map_.rawSize()
                    << " coarse=" << static_map_.coarseSize()
                    << " fine=" << static_map_.fineSize()
                    << " map_id=" << static_map_.metadata().map_id
                    << " sha256=" << static_map_.metadata().pcd_sha256
                    << " exclusions=" << exclusion_boxes_.size()
                    << " output_frame=" << output_frame_
                    << " calibrated=" << std::boolalpha << calibration_enabled_);

    raw_pose_pub_ = pnh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("raw_pose", 1);
    accepted_pose_pub_ = pnh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("accepted_pose", 1);
    accepted_transform_pub_ =
        pnh_.advertise<geometry_msgs::TransformStamped>("accepted_transform", 1);
    global_pose_pub_ = pnh_.advertise<geometry_msgs::PoseStamped>("global_pose", 1);
    if (calibration_enabled_) {
      field_pose_pub_ = pnh_.advertise<geometry_msgs::PoseStamped>("field_pose", 1);
    }
    candidate_transform_pub_ =
        pnh_.advertise<geometry_msgs::TransformStamped>("map_to_camera_init_candidate", 1);
    status_pub_ = pnh_.advertise<diagnostic_msgs::DiagnosticArray>("status", 5);
    if (publish_aligned_cloud_) {
      aligned_cloud_pub_ = pnh_.advertise<sensor_msgs::PointCloud2>("aligned_cloud", 1);
    }

    odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(
        odom_topic_, 200, &GlobalLocalizerNode::odomCallback, this,
        ros::TransportHints().tcpNoDelay());
    cloud_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(
        cloud_topic_, 1, &GlobalLocalizerNode::cloudCallback, this,
        ros::TransportHints().tcpNoDelay());

    running_.store(true);
    worker_ = std::thread(&GlobalLocalizerNode::workerLoop, this);
    ROS_WARN_STREAM("Global localizer ready: map=" << map_path_
                    << " rate=" << processing_rate_hz_ << "Hz"
                    << " shadow_mode=" << std::boolalpha << shadow_mode_
                    << " control_approved=" << control_approved_
                    << " publish_tf=" << std::boolalpha << publish_tf_
                    << " global_pose_max_correction_age="
                    << global_pose_max_correction_age_s_ << "s"
                    << " cloud=" << cloud_topic_ << " odom=" << odom_topic_);
  }

  ~GlobalLocalizerNode() {
    running_.store(false);
    pending_condition_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

 private:
  void loadParameters() {
    pnh_.param<std::string>("map_path", map_path_, std::string());
    pnh_.param<std::string>("map/metadata_path", map_metadata_path_, std::string());
    pnh_.param<std::string>("map/expected_id", expected_map_id_, std::string());
    pnh_.param<std::string>("map_frame", map_frame_, "map");
    pnh_.param("calibration/enabled", calibration_enabled_, false);
    pnh_.param<std::string>("calibration/path", calibration_path_, std::string());
    pnh_.param<std::string>("local_frame", local_frame_, "camera_init");
    pnh_.param<std::string>("body_frame", body_frame_, "body");
    pnh_.param<std::string>("odom_topic", odom_topic_, "/Odometry");
    pnh_.param<std::string>("cloud_topic", cloud_topic_, "/cloud_registered_body");
    pnh_.param<std::string>("cloud_frame", cloud_frame_, "body");
    if (cloud_frame_ != body_frame_ && cloud_frame_ != local_frame_) {
      throw std::runtime_error("cloud_frame must equal body_frame or local_frame");
    }
    pnh_.param("shadow_mode", shadow_mode_, true);
    pnh_.param("control_approved", control_approved_, false);
    pnh_.param("publish_tf", publish_tf_, false);
    pnh_.param("publish_aligned_cloud", publish_aligned_cloud_, false);
    if (shadow_mode_ && publish_tf_) {
      ROS_WARN("shadow_mode=true forces publish_tf=false");
      publish_tf_ = false;
    }
    if (shadow_mode_ && control_approved_) {
      throw std::runtime_error(
          "control_approved=true is invalid while shadow_mode=true");
    }
    if (publish_tf_) tf_broadcaster_.reset(new tf2_ros::TransformBroadcaster);

    pnh_.param("processing_rate", processing_rate_hz_, 1.0);
    pnh_.param("enforce_input_age", enforce_input_age_, true);
    pnh_.param("max_input_age", max_input_age_s_, 0.5);
    pnh_.param("output/global_pose_max_correction_age",
               global_pose_max_correction_age_s_, 5.0);
    if (global_pose_max_correction_age_s_ <= 0.0) {
      throw std::runtime_error("output/global_pose_max_correction_age must be positive");
    }
    pnh_.param("odom_wait_timeout", odom_wait_timeout_s_, 0.08);
    pnh_.param("odom_buffer_duration", odom_buffer_duration_s_, 2.0);
    pnh_.param("exact_stamp_tolerance", exact_stamp_tolerance_s_, 1e-6);
    pnh_.param("max_interpolation_gap", max_interpolation_gap_s_, 0.15);
    pnh_.param("odom_reset/timestamp_gap", odom_reset_timestamp_gap_s_, 1.0);
    pnh_.param("odom_reset/wall_gap", odom_reset_wall_gap_s_, 1.0);
    pnh_.param("odom_reset/translation_step", odom_reset_translation_step_m_, 0.75);
    double odom_reset_rotation_step_deg = 30.0;
    pnh_.param("odom_reset/rotation_step_deg", odom_reset_rotation_step_deg, 30.0);
    odom_reset_rotation_step_rad_ = degreesToRadians(odom_reset_rotation_step_deg);

    pnh_.param("map/coarse_voxel", coarse_map_voxel_m_, 0.30);
    pnh_.param("map/fine_voxel", fine_map_voxel_m_, 0.08);
    pnh_.param("map/local_radius_xy", local_map_radius_xy_m_, 7.0);
    pnh_.param("map/local_radius_z", local_map_radius_z_m_, 3.0);
    pnh_.param("map/min_local_points", min_local_map_points_, 50);
    loadExclusionBoxes();

    pnh_.param("source/coarse_voxel", coarse_source_voxel_m_, 0.30);
    pnh_.param("source/fine_voxel", fine_source_voxel_m_, 0.08);
    pnh_.param("source/min_points", min_source_points_, 50);
    pnh_.param("covariance/min_translation_variance", min_translation_variance_, 1e-4);
    double min_yaw_std_deg = 0.5;
    pnh_.param("covariance/min_yaw_std_deg", min_yaw_std_deg, 0.5);
    min_yaw_variance_ = std::pow(degreesToRadians(min_yaw_std_deg), 2);

    loadRegistrationConfig("registration/coarse", &coarse_registration_);
    loadRegistrationConfig("registration/fine", &fine_registration_);
    coarse_registration_.max_correspondence_distance_m =
        param("registration/coarse/max_correspondence_distance", 0.80);
    coarse_registration_.max_plane_residual_m =
        param("registration/coarse/max_plane_residual", 0.35);
    coarse_registration_.huber_delta_m = param("registration/coarse/huber_delta", 0.15);
    coarse_registration_.max_source_points =
        paramInt("registration/coarse/max_source_points", 700);
    fine_registration_.max_correspondence_distance_m =
        param("registration/fine/max_correspondence_distance", 0.35);
    fine_registration_.max_plane_residual_m =
        param("registration/fine/max_plane_residual", 0.20);
    fine_registration_.huber_delta_m = param("registration/fine/huber_delta", 0.08);
    fine_registration_.max_source_points = paramInt("registration/fine/max_source_points", 3000);

    pnh_.param("initial/x", initial_transform_.translation.x(), 0.0);
    pnh_.param("initial/y", initial_transform_.translation.y(), 0.0);
    pnh_.param("initial/z", initial_transform_.translation.z(), 0.0);
    double initial_yaw_deg = 0.0;
    pnh_.param("initial/yaw_deg", initial_yaw_deg, 0.0);
    initial_transform_.yaw = degreesToRadians(initial_yaw_deg);
    pnh_.param("initial/search_xy_range", initial_search_xy_range_m_, 0.30);
    pnh_.param("initial/search_xy_step", initial_search_xy_step_m_, 0.30);
    pnh_.param("initial/search_z_range", initial_search_z_range_m_, 0.15);
    pnh_.param("initial/search_z_step", initial_search_z_step_m_, 0.15);
    pnh_.param("initial/search_yaw_range_deg", initial_search_yaw_range_deg_, 6.0);
    pnh_.param("initial/search_yaw_step_deg", initial_search_yaw_step_deg_, 3.0);
    pnh_.param("initial/top_candidates", initial_top_candidates_, 5);
    pnh_.param("initial/score_source_points", initial_score_source_points_, 500);

    QualityGateConfig gate_config;
    pnh_.param("gate/min_inliers", gate_config.min_inliers, 100);
    pnh_.param("gate/min_inlier_ratio", gate_config.min_inlier_ratio, 0.20);
    pnh_.param("gate/allow_relaxed_inlier_ratio",
               gate_config.allow_relaxed_inlier_ratio, false);
    pnh_.param("gate/relaxed_min_inlier_ratio",
               gate_config.relaxed_min_inlier_ratio, 0.16);
    pnh_.param("gate/relaxed_min_inliers", gate_config.relaxed_min_inliers, 500);
    pnh_.param("gate/relaxed_max_rmse", gate_config.relaxed_max_rmse_m, 0.04);
    pnh_.param("gate/relaxed_min_hessian_eigenvalue",
               gate_config.relaxed_min_hessian_eigenvalue, 20.0);
    pnh_.param("gate/relaxed_max_hessian_condition",
               gate_config.relaxed_max_hessian_condition, 200.0);
    pnh_.param("gate/max_rmse", gate_config.max_rmse_m, 0.12);
    pnh_.param("gate/min_hessian_eigenvalue", gate_config.min_hessian_eigenvalue, 1e-4);
    pnh_.param("gate/max_hessian_condition", gate_config.max_hessian_condition, 1e8);
    pnh_.param("gate/max_tracking_translation_step",
               gate_config.max_tracking_translation_step_m, 0.15);
    double max_tracking_yaw_deg = 5.0;
    pnh_.param("gate/max_tracking_yaw_step_deg", max_tracking_yaw_deg, 5.0);
    gate_config.max_tracking_yaw_step_rad = degreesToRadians(max_tracking_yaw_deg);
    pnh_.param("gate/consistency_translation", gate_config.consistency_translation_m, 0.08);
    double consistency_yaw_deg = 3.0;
    pnh_.param("gate/consistency_yaw_deg", consistency_yaw_deg, 3.0);
    gate_config.consistency_yaw_rad = degreesToRadians(consistency_yaw_deg);
    pnh_.param("gate/required_consecutive", gate_config.required_consecutive, 3);
    pnh_.param("gate/relocalization_trigger_rejections",
               gate_config.relocalization_trigger_rejections, 5);
    pnh_.param("gate/relocalization_required_consecutive",
               gate_config.relocalization_required_consecutive, 3);
    quality_gate_.reset(new QualityGate(gate_config));
  }

  double param(const std::string& name, double fallback) {
    double value = fallback;
    pnh_.param(name, value, fallback);
    return value;
  }

  int paramInt(const std::string& name, int fallback) {
    int value = fallback;
    pnh_.param(name, value, fallback);
    return value;
  }

  void loadRegistrationConfig(const std::string& prefix, RegistrationConfig* config) {
    pnh_.param(prefix + "/max_iterations", config->max_iterations, 15);
    pnh_.param(prefix + "/nearest_neighbors", config->nearest_neighbors, 5);
    pnh_.param(prefix + "/max_plane_eigen_ratio", config->max_plane_eigen_ratio, 0.05);
    pnh_.param(prefix + "/min_plane_spread_ratio", config->min_plane_spread_ratio, 0.05);
    pnh_.param(prefix + "/damping", config->damping, 1e-4);
    pnh_.param(prefix + "/convergence_translation", config->convergence_translation_m, 1e-4);
    pnh_.param(prefix + "/convergence_yaw", config->convergence_yaw_rad, 1e-4);
    pnh_.param(prefix + "/yaw_scale", config->yaw_scale_m_per_rad, 1.0);
  }

  static double xmlNumber(const XmlRpc::XmlRpcValue& value) {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) return static_cast<int>(value);
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) return static_cast<double>(value);
    throw std::runtime_error("exclusion-box value must be numeric");
  }

  void loadExclusionBoxes() {
    XmlRpc::XmlRpcValue boxes;
    if (!pnh_.getParam("map/exclusion_boxes", boxes)) return;
    if (boxes.getType() != XmlRpc::XmlRpcValue::TypeArray) {
      throw std::runtime_error("map/exclusion_boxes must be a YAML list");
    }
    for (int index = 0; index < boxes.size(); ++index) {
      const XmlRpc::XmlRpcValue& box = boxes[index];
      if (box.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
          !box.hasMember("min_x") || !box.hasMember("min_y") || !box.hasMember("min_z") ||
          !box.hasMember("max_x") || !box.hasMember("max_y") || !box.hasMember("max_z")) {
        throw std::runtime_error("each exclusion box requires min_x/min_y/min_z/max_x/max_y/max_z");
      }
      ExclusionBox exclusion;
      exclusion.minimum = Eigen::Vector3d(xmlNumber(box["min_x"]), xmlNumber(box["min_y"]),
                                          xmlNumber(box["min_z"]));
      exclusion.maximum = Eigen::Vector3d(xmlNumber(box["max_x"]), xmlNumber(box["max_y"]),
                                          xmlNumber(box["max_z"]));
      if ((exclusion.minimum.array() >= exclusion.maximum.array()).any()) {
        throw std::runtime_error("exclusion-box minimum must be smaller than maximum");
      }
      exclusion_boxes_.push_back(exclusion);
    }
  }

  void resetLocalization(const std::string& reason, const ros::Time& stamp,
                         std::uint64_t odom_epoch) {
    {
      std::lock_guard<std::mutex> lock(pending_mutex_);
      pending_cloud_.reset();
    }
    {
      std::lock_guard<std::mutex> lock(localization_state_mutex_);
      quality_gate_->reset();
      has_qualified_seed_ = false;
      qualified_seed_ = Transform4D();
      last_accepted_stamp_ = ros::Time();
      localization_epoch_ = odom_epoch;
    }
    ROS_ERROR_STREAM("Global localization reset at odom epoch " << odom_epoch << ": " << reason);
    publishFailure(stamp, "RESETTING", reason, 0.0);
  }

  void odomCallback(const nav_msgs::OdometryConstPtr& odom) {
    if (odom->header.frame_id != local_frame_ || odom->child_frame_id != body_frame_) {
      ROS_ERROR_THROTTLE(1.0, "Rejecting odom frame %s -> %s; expected %s -> %s",
                         odom->header.frame_id.c_str(), odom->child_frame_id.c_str(),
                         local_frame_.c_str(), body_frame_.c_str());
      const std::uint64_t odom_epoch = odom_buffer_->resetEpoch();
      resetLocalization("odometry frame changed or does not match configured frames",
                        odom->header.stamp, odom_epoch);
      return;
    }

    const ros::WallTime now = ros::WallTime::now();
    if (!last_odom_reset_wall_.isZero() && odom_reset_wall_gap_s_ > 0.0 &&
        (now - last_odom_reset_wall_).toSec() > odom_reset_wall_gap_s_) {
      const std::uint64_t odom_epoch = odom_buffer_->resetEpoch();
      resetLocalization("odometry input resumed after a wall-time gap", odom->header.stamp,
                        odom_epoch);
    }
    last_odom_reset_wall_ = now;

    const OdomAddResult add_result = odom_buffer_->add(odom);
    if (!add_result.accepted) {
      ROS_ERROR_THROTTLE(1.0, "Rejecting invalid odometry: %s", add_result.reason.c_str());
      return;
    }
    updateInputRate(true);
    if (add_result.reset_required) {
      resetLocalization(add_result.reason, odom->header.stamp, add_result.epoch);
    }
    publishGlobalPose(odom);
  }

  void publishGlobalPose(const nav_msgs::OdometryConstPtr& odom) {
    Transform4D map_to_local;
    ros::Time accepted_stamp;
    {
      std::lock_guard<std::mutex> lock(localization_state_mutex_);
      if (!quality_gate_->hasAccepted()) return;
      map_to_local = quality_gate_->acceptedTransform();
      accepted_stamp = last_accepted_stamp_;
    }
    if (accepted_stamp.isZero()) return;
    const double correction_age = (odom->header.stamp - accepted_stamp).toSec();
    if (correction_age > global_pose_max_correction_age_s_) return;

    const geometry_msgs::Pose& local_pose = odom->pose.pose;
    Eigen::Quaterniond local_orientation(local_pose.orientation.w,
                                         local_pose.orientation.x,
                                         local_pose.orientation.y,
                                         local_pose.orientation.z);
    if (!local_orientation.coeffs().allFinite() || local_orientation.norm() < 1e-6) return;
    local_orientation.normalize();
    Eigen::Isometry3d local_to_body = Eigen::Isometry3d::Identity();
    local_to_body.linear() = local_orientation.toRotationMatrix();
    local_to_body.translation() = Eigen::Vector3d(
        local_pose.position.x, local_pose.position.y, local_pose.position.z);

    const Eigen::Isometry3d map_to_body = composeMapToBody(map_to_local, local_to_body);
    Eigen::Quaterniond map_orientation(map_to_body.linear());
    map_orientation.normalize();
    if (map_orientation.w() < 0.0) map_orientation.coeffs() *= -1.0;

    geometry_msgs::PoseStamped message;
    message.header.stamp = odom->header.stamp;
    message.header.frame_id = output_frame_;
    message.pose.position.x = map_to_body.translation().x();
    message.pose.position.y = map_to_body.translation().y();
    message.pose.position.z = map_to_body.translation().z();
    message.pose.orientation.x = map_orientation.x();
    message.pose.orientation.y = map_orientation.y();
    message.pose.orientation.z = map_orientation.z();
    message.pose.orientation.w = map_orientation.w();
    global_pose_pub_.publish(message);
    if (calibration_enabled_) field_pose_pub_.publish(message);
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud) {
    if (cloud->header.frame_id != cloud_frame_) {
      ROS_ERROR_THROTTLE(1.0, "Rejecting cloud frame %s; expected %s",
                         cloud->header.frame_id.c_str(), cloud_frame_.c_str());
      return;
    }
    if (cloud->header.stamp.isZero()) {
      ROS_ERROR_THROTTLE(1.0, "Rejecting cloud with zero timestamp");
      return;
    }
    updateInputRate(false);

    const ros::WallTime now = ros::WallTime::now();
    const double minimum_period = processing_rate_hz_ > 0.0 ? 1.0 / processing_rate_hz_ : 1.0;
    if (!last_enqueued_wall_.isZero() && (now - last_enqueued_wall_).toSec() < minimum_period) return;
    last_enqueued_wall_ = now;

    {
      std::lock_guard<std::mutex> lock(pending_mutex_);
      pending_cloud_ = cloud;
    }
    pending_condition_.notify_one();
  }

  void workerLoop() {
    while (running_.load() && ros::ok()) {
      sensor_msgs::PointCloud2ConstPtr cloud;
      {
        std::unique_lock<std::mutex> lock(pending_mutex_);
        pending_condition_.wait(lock, [&] { return !running_.load() || pending_cloud_; });
        if (!running_.load()) return;
        cloud = pending_cloud_;
        pending_cloud_.reset();
      }
      processCloud(cloud);
    }
  }

  bool lookupOdomWithWait(const ros::Time& stamp, OdomLookupResult* result, std::string* reason) {
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(odom_wait_timeout_s_);
    do {
      if (odom_buffer_->lookup(stamp, result, reason)) return true;
      if (ros::WallTime::now() >= deadline) break;
      ros::WallDuration(0.005).sleep();
    } while (running_.load() && ros::ok());
    return false;
  }

  RegistrationResult initialSearch(const PointCloud::ConstPtr& coarse_source,
                                   const Eigen::Isometry3d& camera_init_to_body) {
    struct ScoredCandidate {
      double score;
      Transform4D transform;
    };
    std::vector<ScoredCandidate> candidates;
    RegistrationConfig score_config = coarse_registration_;
    score_config.max_source_points = initial_score_source_points_;
    const auto x_offsets = offsets(initial_search_xy_range_m_, initial_search_xy_step_m_);
    const auto y_offsets = offsets(initial_search_xy_range_m_, initial_search_xy_step_m_);
    const auto z_offsets = offsets(initial_search_z_range_m_, initial_search_z_step_m_);
    const auto yaw_offsets_deg = offsets(initial_search_yaw_range_deg_, initial_search_yaw_step_deg_);

    for (const double dx : x_offsets) {
      for (const double dy : y_offsets) {
        for (const double dz : z_offsets) {
          for (const double dyaw_deg : yaw_offsets_deg) {
            Transform4D seed = initial_transform_;
            seed.translation += Eigen::Vector3d(dx, dy, dz);
            seed.yaw = normalizeAngle(seed.yaw + degreesToRadians(dyaw_deg));
            const RegistrationResult evaluation =
                coarse_registration_engine_.evaluate(coarse_source, camera_init_to_body,
                                                     seed, score_config);
            if (!evaluation.converged || !std::isfinite(evaluation.rmse)) continue;
            const double score = evaluation.rmse + 0.20 * (1.0 - evaluation.inlier_ratio);
            candidates.push_back({score, seed});
          }
        }
      }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const ScoredCandidate& lhs, const ScoredCandidate& rhs) {
                return lhs.score < rhs.score;
              });
    if (candidates.empty()) {
      RegistrationResult failed;
      failed.message = "initial search found no candidate with valid correspondences";
      return failed;
    }

    RegistrationResult best;
    double best_score = std::numeric_limits<double>::infinity();
    const int count = std::min<int>(std::max(1, initial_top_candidates_), candidates.size());
    for (int index = 0; index < count; ++index) {
      RegistrationResult aligned = coarse_registration_engine_.align(
          coarse_source, camera_init_to_body, candidates[static_cast<std::size_t>(index)].transform,
          coarse_registration_);
      if (!aligned.converged || !std::isfinite(aligned.rmse)) continue;
      const double score = aligned.rmse + 0.20 * (1.0 - aligned.inlier_ratio);
      if (score < best_score) {
        best_score = score;
        best = aligned;
      }
    }
    if (!best.converged) best.message = "all top initial candidates failed coarse optimization";
    return best;
  }

  RegistrationResult registerCloud(const PointCloud::ConstPtr& coarse_source,
                                   const PointCloud::ConstPtr& fine_source,
                                   const Eigen::Isometry3d& camera_init_to_body,
                                   const Transform4D& seed, bool has_tracking_seed,
                                   int* local_coarse_points, int* local_fine_points) {
    const Eigen::Vector3d predicted_body =
        (seed.isometry() * camera_init_to_body).translation();
    const double extra_radius = has_tracking_seed ? 0.0 : initial_search_xy_range_m_;
    PointCloud::Ptr local_coarse = static_map_.cropCoarse(
        predicted_body, local_map_radius_xy_m_ + extra_radius, local_map_radius_z_m_);
    PointCloud::Ptr local_fine = static_map_.cropFine(
        predicted_body, local_map_radius_xy_m_ + extra_radius, local_map_radius_z_m_);
    *local_coarse_points = static_cast<int>(local_coarse->size());
    *local_fine_points = static_cast<int>(local_fine->size());
    if (local_coarse->size() < static_cast<std::size_t>(min_local_map_points_) ||
        local_fine->size() < static_cast<std::size_t>(min_local_map_points_)) {
      RegistrationResult failed;
      failed.message = "local static map contains too few points";
      return failed;
    }

    std::string target_error;
    if (!coarse_registration_engine_.setTarget(local_coarse, &target_error)) {
      RegistrationResult failed;
      failed.message = target_error;
      return failed;
    }

    RegistrationResult coarse_result;
    if (!has_tracking_seed) {
      coarse_result = initialSearch(coarse_source, camera_init_to_body);
    } else {
      coarse_result = coarse_registration_engine_.align(
          coarse_source, camera_init_to_body, seed, coarse_registration_);
    }
    if (!coarse_result.converged) return coarse_result;

    if (!fine_registration_engine_.setTarget(local_fine, &target_error)) {
      RegistrationResult failed;
      failed.message = target_error;
      return failed;
    }
    return fine_registration_engine_.align(fine_source, camera_init_to_body,
                                           coarse_result.transform, fine_registration_);
  }

  void processCloud(const sensor_msgs::PointCloud2ConstPtr& message) {
    const auto process_start = std::chrono::steady_clock::now();
    const std::clock_t cpu_start = std::clock();
    const std::uint64_t process_epoch = odom_buffer_->epoch();
    const ros::Time now = ros::Time::now();
    const double input_age = (!now.isZero() && now >= message->header.stamp)
                                 ? (now - message->header.stamp).toSec()
                                 : 0.0;
    if (enforce_input_age_ && input_age > max_input_age_s_) {
      publishFailure(message->header.stamp, "STALE_INPUT", "point cloud exceeds max_input_age",
                     input_age);
      return;
    }

    OdomLookupResult odom;
    std::string odom_error;
    if (!lookupOdomWithWait(message->header.stamp, &odom, &odom_error)) {
      publishFailure(message->header.stamp, "WAIT_ODOM", odom_error, input_age);
      return;
    }
    if (odom.epoch != process_epoch || odom_buffer_->epoch() != process_epoch) {
      publishFailure(message->header.stamp, "RESETTING",
                     "odometry epoch changed while looking up the cloud timestamp", input_age);
      return;
    }
    if (odom.frame_id != local_frame_ || odom.child_frame_id != body_frame_) {
      publishFailure(message->header.stamp, "FRAME_ERROR", "interpolated odom frame mismatch",
                     input_age);
      return;
    }

    PointCloud::Ptr source(new PointCloud);
    pcl::fromROSMsg(*message, *source);
    std::vector<int> valid_indices;
    pcl::removeNaNFromPointCloud(*source, *source, valid_indices);
    if (source->size() < static_cast<std::size_t>(min_source_points_)) {
      publishFailure(message->header.stamp, "NO_POINTS", "source cloud contains too few points",
                     input_age);
      return;
    }
    if (cloud_frame_ == local_frame_) {
      PointCloud::Ptr source_body(new PointCloud);
      pcl::transformPointCloud(*source, *source_body,
                               odom.camera_init_to_body.inverse().matrix().cast<float>());
      source = source_body;
    }
    PointCloud::Ptr coarse_source = voxelized(source, coarse_source_voxel_m_);
    PointCloud::Ptr fine_source = voxelized(source, fine_source_voxel_m_);
    if (coarse_source->size() < static_cast<std::size_t>(min_source_points_) ||
        fine_source->size() < static_cast<std::size_t>(min_source_points_)) {
      publishFailure(message->header.stamp, "NO_POINTS", "downsampled source contains too few points",
                     input_age);
      return;
    }

    int local_coarse_points = 0;
    int local_fine_points = 0;
    Transform4D registration_seed;
    bool has_tracking_seed = false;
    {
      std::lock_guard<std::mutex> lock(localization_state_mutex_);
      if (localization_epoch_ != process_epoch || odom_buffer_->epoch() != process_epoch) {
        publishFailure(message->header.stamp, "RESETTING",
                       "odometry epoch does not match the localization seed epoch", input_age);
        return;
      }
      if (quality_gate_->isRelocalizing() && has_qualified_seed_) {
        registration_seed = qualified_seed_;
        has_tracking_seed = true;
      } else if (quality_gate_->hasAccepted()) {
        registration_seed = quality_gate_->acceptedTransform();
        has_tracking_seed = true;
      } else if (has_qualified_seed_) {
        registration_seed = qualified_seed_;
        has_tracking_seed = true;
      } else {
        registration_seed = initial_transform_;
      }
    }
    RegistrationResult result = registerCloud(coarse_source, fine_source,
                                              odom.camera_init_to_body, registration_seed,
                                              has_tracking_seed,
                                              &local_coarse_points, &local_fine_points);
    result.duration_ms = std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - process_start)
                             .count();
    const double cpu_duration_ms =
        1000.0 * static_cast<double>(std::clock() - cpu_start) /
        static_cast<double>(CLOCKS_PER_SEC);
    std::lock_guard<std::mutex> state_lock(localization_state_mutex_);
    if (localization_epoch_ != process_epoch || odom_buffer_->epoch() != process_epoch) {
      publishFailure(message->header.stamp, "RESETTING",
                     "discarded registration result produced across odometry epochs", input_age);
      return;
    }

    const GateDecision decision = quality_gate_->evaluate(result);
    if (decision.qualified) {
      qualified_seed_ = result.transform;
      has_qualified_seed_ = true;
    } else if (!quality_gate_->hasAccepted()) {
      has_qualified_seed_ = false;
    }

    if (result.converged && result.transform.finite()) {
      publishPose(raw_pose_pub_, message->header.stamp, result);
      publishCandidateTransform(message->header.stamp, result.transform);
      if (publish_aligned_cloud_) {
        publishAlignedCloud(message->header.stamp, fine_source, odom.camera_init_to_body,
                            result.transform);
      }
    }
    if (decision.accepted_updated_this_frame) {
      last_accepted_stamp_ = message->header.stamp;
      publishPose(accepted_pose_pub_, message->header.stamp, result);
      const Transform4D accepted_transform = quality_gate_->acceptedTransform();
      publishAcceptedTransform(message->header.stamp, accepted_transform);
      if (publish_tf_) publishTf(message->header.stamp, accepted_transform);
    }
    last_processing_cpu_ms_.store(cpu_duration_ms);
    publishStatus(message->header.stamp, input_age, odom, source->size(), coarse_source->size(),
                  fine_source->size(), local_coarse_points, local_fine_points, result, decision);
  }

  void updateInputRate(bool odometry) {
    const ros::WallTime now = ros::WallTime::now();
    std::lock_guard<std::mutex> lock(rate_mutex_);
    ros::WallTime& last = odometry ? last_odom_wall_ : last_cloud_wall_;
    double& rate = odometry ? odom_rate_hz_ : cloud_rate_hz_;
    if (!last.isZero()) {
      const double interval = (now - last).toSec();
      if (interval > 1e-6 && interval < 2.0) {
        const double instant_rate = 1.0 / interval;
        rate = rate > 0.0 ? 0.9 * rate + 0.1 * instant_rate : instant_rate;
      }
    }
    last = now;
  }

  void publishPose(const ros::Publisher& publisher, const ros::Time& stamp,
                   const RegistrationResult& result) {
    if (!result.transform.finite()) return;
    geometry_msgs::PoseWithCovarianceStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = output_frame_;
    message.pose.pose.position.x = result.transform.translation.x();
    message.pose.pose.position.y = result.transform.translation.y();
    message.pose.pose.position.z = result.transform.translation.z();
    message.pose.pose.orientation.z = std::sin(result.transform.yaw * 0.5);
    message.pose.pose.orientation.w = std::cos(result.transform.yaw * 0.5);
    message.pose.covariance.fill(0.0);
    message.pose.covariance[21] = 1e6;
    message.pose.covariance[28] = 1e6;
    if (result.covariance_valid && result.covariance.allFinite()) {
      Eigen::Matrix4d covariance = result.covariance;
      for (int index = 0; index < 3; ++index) {
        covariance(index, index) = std::max(covariance(index, index),
                                            min_translation_variance_);
      }
      covariance(3, 3) = std::max(covariance(3, 3), min_yaw_variance_);
      const std::array<int, 4> ros_indices = {0, 1, 2, 5};
      for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
          message.pose.covariance[static_cast<std::size_t>(ros_indices[row] * 6 +
                                                           ros_indices[column])] =
              covariance(row, column);
        }
      }
    } else {
      message.pose.covariance[0] = 1e6;
      message.pose.covariance[7] = 1e6;
      message.pose.covariance[14] = 1e6;
      message.pose.covariance[35] = 1e6;
    }
    publisher.publish(message);
  }

  void publishCandidateTransform(const ros::Time& stamp, const Transform4D& transform) {
    if (!transform.finite()) return;
    geometry_msgs::TransformStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = output_frame_;
    message.child_frame_id = local_frame_;
    message.transform.translation.x = transform.translation.x();
    message.transform.translation.y = transform.translation.y();
    message.transform.translation.z = transform.translation.z();
    message.transform.rotation.z = std::sin(transform.yaw * 0.5);
    message.transform.rotation.w = std::cos(transform.yaw * 0.5);
    candidate_transform_pub_.publish(message);
  }

  void publishAcceptedTransform(const ros::Time& stamp, const Transform4D& transform) {
    if (!transform.finite()) return;
    geometry_msgs::TransformStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = output_frame_;
    message.child_frame_id = local_frame_;
    message.transform.translation.x = transform.translation.x();
    message.transform.translation.y = transform.translation.y();
    message.transform.translation.z = transform.translation.z();
    message.transform.rotation.z = std::sin(transform.yaw * 0.5);
    message.transform.rotation.w = std::cos(transform.yaw * 0.5);
    accepted_transform_pub_.publish(message);
  }

  void publishTf(const ros::Time& stamp, const Transform4D& transform) {
    geometry_msgs::TransformStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = output_frame_;
    message.child_frame_id = local_frame_;
    message.transform.translation.x = transform.translation.x();
    message.transform.translation.y = transform.translation.y();
    message.transform.translation.z = transform.translation.z();
    message.transform.rotation.z = std::sin(transform.yaw * 0.5);
    message.transform.rotation.w = std::cos(transform.yaw * 0.5);
    if (tf_broadcaster_) tf_broadcaster_->sendTransform(message);
  }

  void publishAlignedCloud(const ros::Time& stamp, const PointCloud::ConstPtr& source_body,
                           const Eigen::Isometry3d& camera_init_to_body,
                           const Transform4D& transform) {
    PointCloud aligned;
    const Eigen::Matrix4f map_to_body =
        (transform.isometry() * camera_init_to_body).matrix().cast<float>();
    pcl::transformPointCloud(*source_body, aligned, map_to_body);
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(aligned, message);
    message.header.stamp = stamp;
    message.header.frame_id = output_frame_;
    aligned_cloud_pub_.publish(message);
  }

  void publishFailure(const ros::Time& stamp, const std::string& state,
                      const std::string& reason, double input_age) {
    diagnostic_msgs::DiagnosticArray array;
    array.header.stamp = stamp;
    diagnostic_msgs::DiagnosticStatus status;
    status.level = diagnostic_msgs::DiagnosticStatus::WARN;
    status.name = "fast_lio_global_localization";
    status.hardware_id = "shadow_static_map_localizer";
    status.message = reason;
    status.values.push_back(keyValue("state", state));
    status.values.push_back(keyValue("input_age_s", toString(input_age)));
    status.values.push_back(keyValue("odom_buffer_size", std::to_string(odom_buffer_->size())));
    status.values.push_back(keyValue("shadow_mode", shadow_mode_ ? "true" : "false"));
    status.values.push_back(
        keyValue("control_approved", control_approved_ ? "true" : "false"));
    status.values.push_back(keyValue("map_id", static_map_.metadata().map_id));
    status.values.push_back(keyValue("map_sha256", static_map_.metadata().pcd_sha256));
    status.values.push_back(keyValue("output_frame", output_frame_));
    status.values.push_back(
        keyValue("localization_epoch", std::to_string(odom_buffer_->epoch())));
    status.values.push_back(keyValue("accepted_updated_this_frame", "false"));
    status.values.push_back(keyValue("global_pose_valid", "false"));
    array.status.push_back(status);
    status_pub_.publish(array);
  }

  void publishStatus(const ros::Time& stamp, double input_age, const OdomLookupResult& odom,
                     std::size_t raw_source_points, std::size_t coarse_source_points,
                     std::size_t fine_source_points, int local_coarse_points,
                     int local_fine_points, const RegistrationResult& result,
                     const GateDecision& decision) {
    diagnostic_msgs::DiagnosticArray array;
    array.header.stamp = stamp;
    diagnostic_msgs::DiagnosticStatus status;
    status.level = decision.accepted_updated_this_frame
                       ? diagnostic_msgs::DiagnosticStatus::OK
                       : diagnostic_msgs::DiagnosticStatus::WARN;
    status.name = "fast_lio_global_localization";
    status.hardware_id = "shadow_static_map_localizer";
    status.message = decision.reason.empty() ? result.message : decision.reason;
    const std::string state = decision.accepted_updated_this_frame
                                  ? "TRACKING"
                                  : (decision.relocalizing
                                         ? "RELOCALIZING"
                                         : (decision.has_valid_accepted_transform
                                         ? "DEGRADED"
                                         : (decision.qualified ? "INITIALIZING" : "FROZEN")));
    status.values.push_back(keyValue("state", state));
    status.values.push_back(keyValue("has_valid_accepted_transform",
                                     decision.has_valid_accepted_transform ? "true" : "false"));
    status.values.push_back(keyValue("accepted_updated_this_frame",
                                     decision.accepted_updated_this_frame ? "true" : "false"));
    status.values.push_back(keyValue("relaxed_quality",
                                     decision.relaxed_quality ? "true" : "false"));
    status.values.push_back(keyValue("relocalizing",
                                     decision.relocalizing ? "true" : "false"));
    status.values.push_back(keyValue("consecutive_rejections",
                                     std::to_string(decision.consecutive_rejections)));
    status.values.push_back(keyValue("shadow_mode", shadow_mode_ ? "true" : "false"));
    status.values.push_back(
        keyValue("control_approved", control_approved_ ? "true" : "false"));
    status.values.push_back(keyValue("publish_tf", publish_tf_ ? "true" : "false"));
    status.values.push_back(keyValue("map_id", static_map_.metadata().map_id));
    status.values.push_back(keyValue("map_sha256", static_map_.metadata().pcd_sha256));
    status.values.push_back(keyValue("output_frame", output_frame_));
    status.values.push_back(keyValue("calibration_enabled",
                                     calibration_enabled_ ? "true" : "false"));
    status.values.push_back(keyValue("exact_stamp_match", odom.exact_stamp_match ? "true" : "false"));
    status.values.push_back(keyValue("nearest_stamp_error_s", toString(odom.nearest_stamp_error_s)));
    status.values.push_back(keyValue("interpolation_interval_s", toString(odom.interpolation_interval_s)));
    status.values.push_back(keyValue("odom_epoch", std::to_string(odom.epoch)));
    status.values.push_back(keyValue("localization_epoch", std::to_string(localization_epoch_)));
    status.values.push_back(keyValue("input_age_s", toString(input_age)));
    status.values.push_back(keyValue("raw_source_points", std::to_string(raw_source_points)));
    status.values.push_back(keyValue("coarse_source_points", std::to_string(coarse_source_points)));
    status.values.push_back(keyValue("fine_source_points", std::to_string(fine_source_points)));
    status.values.push_back(keyValue("local_coarse_points", std::to_string(local_coarse_points)));
    status.values.push_back(keyValue("local_fine_points", std::to_string(local_fine_points)));
    status.values.push_back(keyValue("inliers", std::to_string(result.inliers)));
    status.values.push_back(keyValue("inlier_ratio", toString(result.inlier_ratio)));
    status.values.push_back(keyValue("rmse_m", toString(result.rmse)));
    status.values.push_back(keyValue("min_hessian_eigenvalue", toString(result.min_hessian_eigenvalue)));
    status.values.push_back(keyValue("hessian_condition", toString(result.hessian_condition)));
    status.values.push_back(keyValue("registration_duration_ms", toString(result.duration_ms, 3)));
    double odom_rate = 0.0;
    double cloud_rate = 0.0;
    {
      std::lock_guard<std::mutex> lock(rate_mutex_);
      odom_rate = odom_rate_hz_;
      cloud_rate = cloud_rate_hz_;
    }
    status.values.push_back(keyValue("processing_cpu_ms", toString(last_processing_cpu_ms_.load(), 3)));
    status.values.push_back(keyValue("odom_receive_rate_hz", toString(odom_rate, 2)));
    status.values.push_back(keyValue("cloud_receive_rate_hz", toString(cloud_rate, 2)));
    status.values.push_back(keyValue("consistency_count", std::to_string(decision.consecutive)));
    const double accepted_age = !last_accepted_stamp_.isZero() && stamp >= last_accepted_stamp_
                                    ? (stamp - last_accepted_stamp_).toSec()
                                    : std::numeric_limits<double>::infinity();
    status.values.push_back(keyValue("accepted_transform_age_s", toString(accepted_age)));
    const bool global_pose_valid = decision.has_valid_accepted_transform &&
                                   accepted_age <= global_pose_max_correction_age_s_;
    status.values.push_back(keyValue("global_pose_valid",
                                     global_pose_valid ? "true" : "false"));
    status.values.push_back(keyValue("covariance_valid", result.covariance_valid ? "true" : "false"));
    const bool candidate_valid = result.converged && result.transform.finite();
    Transform4D reported_transform;
    std::string transform_source = "none";
    if (decision.has_valid_accepted_transform) {
      reported_transform = quality_gate_->acceptedTransform();
      transform_source = "accepted";
    } else if (candidate_valid) {
      reported_transform = result.transform;
      transform_source = "candidate";
    } else {
      reported_transform.translation.setConstant(std::numeric_limits<double>::quiet_NaN());
      reported_transform.yaw = std::numeric_limits<double>::quiet_NaN();
    }
    status.values.push_back(keyValue("candidate_valid", candidate_valid ? "true" : "false"));
    status.values.push_back(keyValue("reported_transform_source", transform_source));
    status.values.push_back(keyValue("map_to_camera_init_x",
                                     toString(reported_transform.translation.x())));
    status.values.push_back(keyValue("map_to_camera_init_y",
                                     toString(reported_transform.translation.y())));
    status.values.push_back(keyValue("map_to_camera_init_z",
                                     toString(reported_transform.translation.z())));
    status.values.push_back(keyValue("map_to_camera_init_yaw_deg",
                                     toString(reported_transform.yaw * 180.0 / kPi)));
    array.status.push_back(status);
    status_pub_.publish(array);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber odom_sub_;
  ros::Subscriber cloud_sub_;
  ros::Publisher raw_pose_pub_;
  ros::Publisher accepted_pose_pub_;
  ros::Publisher accepted_transform_pub_;
  ros::Publisher global_pose_pub_;
  ros::Publisher field_pose_pub_;
  ros::Publisher candidate_transform_pub_;
  ros::Publisher status_pub_;
  ros::Publisher aligned_cloud_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::string map_path_;
  std::string map_metadata_path_;
  std::string expected_map_id_;
  std::string map_frame_;
  std::string output_frame_;
  std::string calibration_path_;
  std::string local_frame_;
  std::string body_frame_;
  std::string odom_topic_;
  std::string cloud_topic_;
  std::string cloud_frame_;
  bool shadow_mode_ = true;
  bool control_approved_ = false;
  bool calibration_enabled_ = false;
  bool publish_tf_ = false;
  bool publish_aligned_cloud_ = false;
  bool enforce_input_age_ = true;
  double processing_rate_hz_ = 1.0;
  double max_input_age_s_ = 0.5;
  double global_pose_max_correction_age_s_ = 5.0;
  double odom_wait_timeout_s_ = 0.08;
  double odom_buffer_duration_s_ = 2.0;
  double exact_stamp_tolerance_s_ = 1e-6;
  double max_interpolation_gap_s_ = 0.15;
  double odom_reset_timestamp_gap_s_ = 1.0;
  double odom_reset_wall_gap_s_ = 1.0;
  double odom_reset_translation_step_m_ = 0.75;
  double odom_reset_rotation_step_rad_ = 0.5235987756;

  double coarse_map_voxel_m_ = 0.30;
  double fine_map_voxel_m_ = 0.08;
  double local_map_radius_xy_m_ = 7.0;
  double local_map_radius_z_m_ = 3.0;
  int min_local_map_points_ = 50;
  std::vector<ExclusionBox> exclusion_boxes_;
  double coarse_source_voxel_m_ = 0.30;
  double fine_source_voxel_m_ = 0.08;
  int min_source_points_ = 50;
  double min_translation_variance_ = 1e-4;
  double min_yaw_variance_ = 7.61543549e-5;

  RegistrationConfig coarse_registration_;
  RegistrationConfig fine_registration_;
  Transform4D initial_transform_;
  double initial_search_xy_range_m_ = 0.30;
  double initial_search_xy_step_m_ = 0.30;
  double initial_search_z_range_m_ = 0.15;
  double initial_search_z_step_m_ = 0.15;
  double initial_search_yaw_range_deg_ = 6.0;
  double initial_search_yaw_step_deg_ = 3.0;
  int initial_top_candidates_ = 5;
  int initial_score_source_points_ = 500;

  StaticMap static_map_;
  MapCalibration map_calibration_;
  FourDofRegistration coarse_registration_engine_;
  FourDofRegistration fine_registration_engine_;
  std::unique_ptr<OdomBuffer> odom_buffer_;
  std::unique_ptr<QualityGate> quality_gate_;
  std::mutex localization_state_mutex_;
  std::uint64_t localization_epoch_ = 0;
  bool has_qualified_seed_ = false;
  Transform4D qualified_seed_;
  ros::Time last_accepted_stamp_;

  std::atomic<bool> running_{false};
  std::thread worker_;
  std::mutex pending_mutex_;
  std::condition_variable pending_condition_;
  sensor_msgs::PointCloud2ConstPtr pending_cloud_;
  ros::WallTime last_enqueued_wall_;
  ros::WallTime last_odom_reset_wall_;
  std::mutex rate_mutex_;
  ros::WallTime last_odom_wall_;
  ros::WallTime last_cloud_wall_;
  double odom_rate_hz_ = 0.0;
  double cloud_rate_hz_ = 0.0;
  std::atomic<double> last_processing_cpu_ms_{0.0};
};

}  // namespace fast_lio_global_localization

int main(int argc, char** argv) {
  ros::init(argc, argv, "fast_lio_global_localizer");
  try {
    fast_lio_global_localization::GlobalLocalizerNode node;
    ros::spin();
  } catch (const std::exception& exception) {
    ROS_FATAL("Failed to start global localizer: %s", exception.what());
    return 1;
  }
  return 0;
}
