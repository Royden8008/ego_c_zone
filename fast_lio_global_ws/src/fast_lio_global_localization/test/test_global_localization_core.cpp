#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <nav_msgs/Odometry.h>
#include <pcl/io/pcd_io.h>
#include <unistd.h>

#include "fast_lio_global_localization/four_dof_registration.hpp"
#include "fast_lio_global_localization/map_calibration.hpp"
#include "fast_lio_global_localization/odom_buffer.hpp"
#include "fast_lio_global_localization/quality_gate.hpp"
#include "fast_lio_global_localization/static_map.hpp"

namespace fast_lio_global_localization {
namespace {

nav_msgs::OdometryConstPtr makeOdom(double stamp, const Eigen::Vector3d& position,
                                    const Eigen::Quaterniond& orientation,
                                    const Eigen::Vector3d& velocity,
                                    const std::string& frame_id = "camera_init",
                                    const std::string& child_frame_id = "body") {
  nav_msgs::OdometryPtr message(new nav_msgs::Odometry);
  message->header.stamp = ros::Time(stamp);
  message->header.frame_id = frame_id;
  message->child_frame_id = child_frame_id;
  message->pose.pose.position.x = position.x();
  message->pose.pose.position.y = position.y();
  message->pose.pose.position.z = position.z();
  message->pose.pose.orientation.x = orientation.x();
  message->pose.pose.orientation.y = orientation.y();
  message->pose.pose.orientation.z = orientation.z();
  message->pose.pose.orientation.w = orientation.w();
  message->twist.twist.linear.x = velocity.x();
  message->twist.twist.linear.y = velocity.y();
  message->twist.twist.linear.z = velocity.z();
  return message;
}

void addPoint(PointCloud* cloud, double x, double y, double z) {
  PointT point;
  point.x = static_cast<float>(x);
  point.y = static_cast<float>(y);
  point.z = static_cast<float>(z);
  point.intensity = 1.0F;
  cloud->push_back(point);
}

PointCloud::Ptr makeRoomMap() {
  PointCloud::Ptr map(new PointCloud);
  for (double x = -2.0; x <= 2.0001; x += 0.10) {
    for (double y = -2.0; y <= 2.0001; y += 0.10) addPoint(map.get(), x, y, 0.0);
  }
  for (double y = -2.0; y <= 2.0001; y += 0.10) {
    for (double z = 0.0; z <= 2.0001; z += 0.10) addPoint(map.get(), 2.0, y, z);
  }
  for (double x = -2.0; x <= 2.0001; x += 0.10) {
    for (double z = 0.0; z <= 2.0001; z += 0.10) addPoint(map.get(), x, 2.0, z);
  }
  return map;
}

std::string temporaryPath(const std::string& suffix) {
  return "/tmp/fast_lio_global_localization_" + std::to_string(::getpid()) + suffix;
}

void writeMetadata(const std::string& path, const std::string& digest,
                   const std::string& map_id = "test_map") {
  std::ofstream output(path);
  output << "schema_version: 1\n"
         << "map_id: " << map_id << "\n"
         << "pcd_sha256: " << digest << "\n"
         << "frame_id: map\n"
         << "units: meter\n"
         << "gravity_aligned: true\n"
         << "origin_description: test_origin\n";
}

}  // namespace

TEST(OdomBuffer, ExactAndInterpolatedSe3Lookup) {
  OdomBuffer buffer(2.0, 1e-6, 0.2);
  buffer.add(makeOdom(1.0, Eigen::Vector3d(0.0, 0.0, 0.0),
                      Eigen::Quaterniond::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0)));
  buffer.add(makeOdom(1.1, Eigen::Vector3d(0.1, 0.0, 0.0),
                      Eigen::Quaterniond(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ())),
                      Eigen::Vector3d(1.0, 0.0, 0.0)));

  OdomLookupResult exact;
  std::string reason;
  ASSERT_TRUE(buffer.lookup(ros::Time(1.0), &exact, &reason));
  EXPECT_TRUE(exact.exact_stamp_match);
  EXPECT_EQ(exact.epoch, 0U);
  EXPECT_NEAR(exact.camera_init_to_body.translation().x(), 0.0, 1e-9);

  OdomLookupResult interpolated;
  ASSERT_TRUE(buffer.lookup(ros::Time(1.05), &interpolated, &reason));
  EXPECT_FALSE(interpolated.exact_stamp_match);
  EXPECT_NEAR(interpolated.camera_init_to_body.translation().x(), 0.05, 1e-9);
  EXPECT_NEAR(std::atan2(interpolated.camera_init_to_body.linear()(1, 0),
                         interpolated.camera_init_to_body.linear()(0, 0)),
              0.1, 1e-6);
  EXPECT_NEAR(interpolated.interpolation_interval_s, 0.1, 1e-9);
}

TEST(TransformComposition, ProducesBodyPoseInMapFrame) {
  Transform4D map_to_local;
  map_to_local.translation = Eigen::Vector3d(1.0, 2.0, 0.5);
  map_to_local.yaw = 0.5 * 3.14159265358979323846;

  Eigen::Isometry3d local_to_body = Eigen::Isometry3d::Identity();
  local_to_body.translation() = Eigen::Vector3d(2.0, 0.0, 1.0);
  local_to_body.linear() =
      (Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX()) *
       Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ()))
          .toRotationMatrix();

  const Eigen::Isometry3d map_to_body = composeMapToBody(map_to_local, local_to_body);
  EXPECT_NEAR(map_to_body.translation().x(), 1.0, 1e-9);
  EXPECT_NEAR(map_to_body.translation().y(), 4.0, 1e-9);
  EXPECT_NEAR(map_to_body.translation().z(), 1.5, 1e-9);
  EXPECT_TRUE(map_to_body.linear().isApprox(
      map_to_local.isometry().linear() * local_to_body.linear(), 1e-12));
}

TEST(OdomBuffer, NeverExtrapolates) {
  OdomBuffer buffer(2.0, 1e-6, 0.2);
  buffer.add(makeOdom(1.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
                      Eigen::Vector3d::Zero()));
  OdomLookupResult result;
  std::string reason;
  EXPECT_FALSE(buffer.lookup(ros::Time(1.1), &result, &reason));
  EXPECT_NE(reason.find("extrapolation"), std::string::npos);
}

TEST(OdomBuffer, ReportsTimeRollbackAndClearsOldEpoch) {
  OdomBuffer buffer(2.0, 1e-6, 0.2);
  EXPECT_FALSE(buffer.add(makeOdom(2.0, Eigen::Vector3d::Zero(),
                                   Eigen::Quaterniond::Identity(),
                                   Eigen::Vector3d::Zero())).reset_required);
  OdomLookupResult old_lookup;
  std::string reason;
  ASSERT_TRUE(buffer.lookup(ros::Time(2.0), &old_lookup, &reason));
  EXPECT_EQ(old_lookup.epoch, 0U);

  const OdomAddResult result = buffer.add(makeOdom(
      1.0, Eigen::Vector3d(0.1, 0.0, 0.0), Eigen::Quaterniond::Identity(),
      Eigen::Vector3d::Zero()));
  EXPECT_TRUE(result.accepted);
  EXPECT_TRUE(result.reset_required);
  EXPECT_EQ(result.event, OdomAddEvent::TIME_ROLLBACK);
  EXPECT_EQ(result.epoch, 1U);
  EXPECT_NE(old_lookup.epoch, buffer.epoch());
  EXPECT_EQ(buffer.size(), 1U);

  OdomLookupResult new_lookup;
  ASSERT_TRUE(buffer.lookup(ros::Time(1.0), &new_lookup, &reason));
  EXPECT_EQ(new_lookup.epoch, result.epoch);
}

TEST(OdomBuffer, ExplicitResetAtomicallyAdvancesEpoch) {
  OdomBuffer buffer(2.0, 1e-6, 0.2);
  buffer.add(makeOdom(1.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
                      Eigen::Vector3d::Zero()));
  EXPECT_EQ(buffer.resetEpoch(), 1U);
  EXPECT_EQ(buffer.epoch(), 1U);
  EXPECT_EQ(buffer.size(), 0U);
}

TEST(OdomBuffer, ReportsPoseDiscontinuity) {
  OdomBuffer buffer(2.0, 1e-6, 0.2, 1.0, 0.5, 0.5);
  buffer.add(makeOdom(1.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
                      Eigen::Vector3d::Zero()));
  const OdomAddResult result = buffer.add(makeOdom(
      1.1, Eigen::Vector3d(0.8, 0.0, 0.0), Eigen::Quaterniond::Identity(),
      Eigen::Vector3d::Zero()));
  EXPECT_TRUE(result.reset_required);
  EXPECT_EQ(result.event, OdomAddEvent::POSE_DISCONTINUITY);
}

TEST(OdomBuffer, ReportsTimestampGapAndFrameChange) {
  OdomBuffer buffer(3.0, 1e-6, 0.2, 0.5, 1.0, 1.0);
  buffer.add(makeOdom(1.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
                      Eigen::Vector3d::Zero()));
  const OdomAddResult gap = buffer.add(makeOdom(
      2.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
      Eigen::Vector3d::Zero()));
  EXPECT_TRUE(gap.reset_required);
  EXPECT_EQ(gap.event, OdomAddEvent::INPUT_GAP);

  const OdomAddResult frame_change = buffer.add(makeOdom(
      2.1, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
      Eigen::Vector3d::Zero(), "new_camera_init", "body"));
  EXPECT_TRUE(frame_change.reset_required);
  EXPECT_EQ(frame_change.event, OdomAddEvent::FRAME_CHANGED);
}

TEST(FourDofRegistration, RecoversGravityAlignedMapCorrection) {
  PointCloud::Ptr target = makeRoomMap();
  Transform4D truth;
  truth.translation = Eigen::Vector3d(0.20, -0.15, 0.10);
  truth.yaw = 0.08;
  const Eigen::Isometry3d body_to_map = truth.isometry();

  PointCloud::Ptr source(new PointCloud);
  const Eigen::Isometry3d map_to_body = body_to_map.inverse();
  for (const PointT& map_point : target->points) {
    const Eigen::Vector3d body = map_to_body * Eigen::Vector3d(map_point.x, map_point.y, map_point.z);
    addPoint(source.get(), body.x(), body.y(), body.z());
  }

  FourDofRegistration registration;
  std::string reason;
  ASSERT_TRUE(registration.setTarget(target, &reason));
  Transform4D initial;
  initial.translation = Eigen::Vector3d(0.12, -0.08, 0.04);
  initial.yaw = 0.03;
  RegistrationConfig config;
  config.max_iterations = 30;
  config.max_source_points = 10000;
  config.max_correspondence_distance_m = 0.50;
  config.max_plane_residual_m = 0.30;
  config.max_plane_eigen_ratio = 0.10;
  const RegistrationResult result = registration.align(
      source, Eigen::Isometry3d::Identity(), initial, config);

  ASSERT_TRUE(result.converged) << result.message;
  EXPECT_TRUE(result.covariance_valid);
  EXPECT_TRUE(result.covariance.allFinite());
  EXPECT_GT(result.inliers, 500);
  EXPECT_NEAR(result.transform.translation.x(), truth.translation.x(), 0.03);
  EXPECT_NEAR(result.transform.translation.y(), truth.translation.y(), 0.03);
  EXPECT_NEAR(result.transform.translation.z(), truth.translation.z(), 0.03);
  EXPECT_NEAR(normalizeAngle(result.transform.yaw - truth.yaw), 0.0, 0.02);
}

TEST(FourDofRegistration, RejectsLineNeighborhoodsAsPlanes) {
  PointCloud::Ptr line(new PointCloud);
  for (double x = -2.0; x <= 2.0001; x += 0.05) addPoint(line.get(), x, 0.0, 0.0);

  FourDofRegistration registration;
  std::string reason;
  ASSERT_TRUE(registration.setTarget(line, &reason));
  RegistrationConfig config;
  config.max_source_points = 1000;
  config.max_correspondence_distance_m = 0.20;
  config.min_plane_spread_ratio = 0.05;
  const RegistrationResult result = registration.evaluate(
      line, Eigen::Isometry3d::Identity(), Transform4D(), config);
  EXPECT_FALSE(result.converged);
  EXPECT_EQ(result.inliers, 0);
}

TEST(QualityGate, RequiresConsecutiveQualifiedResults) {
  QualityGateConfig config;
  config.min_inliers = 10;
  config.required_consecutive = 3;
  QualityGate gate(config);
  RegistrationResult result;
  result.converged = true;
  result.rmse = 0.02;
  result.inliers = 100;
  result.considered_points = 120;
  result.inlier_ratio = 100.0 / 120.0;
  result.min_hessian_eigenvalue = 1.0;
  result.hessian_condition = 10.0;

  EXPECT_FALSE(gate.evaluate(result).accepted_updated_this_frame);
  EXPECT_FALSE(gate.evaluate(result).accepted_updated_this_frame);
  const GateDecision acquired = gate.evaluate(result);
  EXPECT_TRUE(acquired.accepted_updated_this_frame);
  EXPECT_TRUE(acquired.has_valid_accepted_transform);
  EXPECT_TRUE(gate.hasAccepted());

  result.transform.translation.x() = 0.01;
  const GateDecision tracking = gate.evaluate(result);
  EXPECT_TRUE(tracking.accepted_updated_this_frame);
  EXPECT_TRUE(tracking.has_valid_accepted_transform);
  EXPECT_EQ(tracking.consecutive, 0);
}

TEST(QualityGate, KeepsAcceptedStateWhenCurrentFrameIsRejected) {
  QualityGateConfig config;
  config.min_inliers = 10;
  config.required_consecutive = 1;
  QualityGate gate(config);
  RegistrationResult result;
  result.converged = true;
  result.rmse = 0.02;
  result.inliers = 100;
  result.inlier_ratio = 0.8;
  result.min_hessian_eigenvalue = 1.0;
  result.hessian_condition = 10.0;
  ASSERT_TRUE(gate.evaluate(result).accepted_updated_this_frame);

  result.converged = false;
  const GateDecision rejected = gate.evaluate(result);
  EXPECT_FALSE(rejected.accepted_updated_this_frame);
  EXPECT_TRUE(rejected.has_valid_accepted_transform);
  EXPECT_TRUE(gate.hasAccepted());
}

TEST(QualityGate, RejectsGeometricallyDegenerateResult) {
  QualityGateConfig config;
  config.min_inliers = 10;
  config.min_hessian_eigenvalue = 0.01;
  QualityGate gate(config);
  RegistrationResult result;
  result.converged = true;
  result.rmse = 0.01;
  result.inliers = 100;
  result.considered_points = 100;
  result.inlier_ratio = 1.0;
  result.min_hessian_eigenvalue = 0.0;
  result.hessian_condition = 100.0;
  const GateDecision decision = gate.evaluate(result);
  EXPECT_FALSE(decision.qualified);
  EXPECT_NE(decision.reason.find("degenerate"), std::string::npos);
}

TEST(QualityGate, AllowsLowRatioOnlyWithStrongSupportingEvidence) {
  QualityGateConfig config;
  config.min_inliers = 100;
  config.min_inlier_ratio = 0.20;
  config.allow_relaxed_inlier_ratio = true;
  config.relaxed_min_inlier_ratio = 0.16;
  config.relaxed_min_inliers = 500;
  config.relaxed_max_rmse_m = 0.04;
  config.relaxed_min_hessian_eigenvalue = 20.0;
  config.relaxed_max_hessian_condition = 200.0;
  config.required_consecutive = 1;
  QualityGate gate(config);

  RegistrationResult result;
  result.converged = true;
  result.rmse = 0.02;
  result.inliers = 700;
  result.inlier_ratio = 0.18;
  result.min_hessian_eigenvalue = 80.0;
  result.hessian_condition = 70.0;
  const GateDecision accepted = gate.evaluate(result);
  EXPECT_TRUE(accepted.relaxed_quality);
  EXPECT_TRUE(accepted.accepted_updated_this_frame);

  gate.reset();
  result.rmse = 0.05;
  const GateDecision rejected = gate.evaluate(result);
  EXPECT_FALSE(rejected.qualified);
  EXPECT_NE(rejected.reason.find("inlier ratio"), std::string::npos);
}

TEST(QualityGate, RelocalizesAfterPersistentRejections) {
  QualityGateConfig config;
  config.min_inliers = 10;
  config.required_consecutive = 1;
  config.relocalization_trigger_rejections = 2;
  config.relocalization_required_consecutive = 3;
  QualityGate gate(config);

  RegistrationResult result;
  result.converged = true;
  result.rmse = 0.02;
  result.inliers = 100;
  result.inlier_ratio = 0.8;
  result.min_hessian_eigenvalue = 1.0;
  result.hessian_condition = 10.0;
  ASSERT_TRUE(gate.evaluate(result).accepted_updated_this_frame);

  result.converged = false;
  EXPECT_FALSE(gate.evaluate(result).relocalizing);
  EXPECT_TRUE(gate.evaluate(result).relocalizing);
  EXPECT_TRUE(gate.isRelocalizing());

  result.converged = true;
  result.transform.translation.x() = 0.30;
  EXPECT_FALSE(gate.evaluate(result).accepted_updated_this_frame);
  EXPECT_FALSE(gate.evaluate(result).accepted_updated_this_frame);
  const GateDecision recovered = gate.evaluate(result);
  EXPECT_TRUE(recovered.accepted_updated_this_frame);
  EXPECT_FALSE(recovered.relocalizing);
  EXPECT_NE(recovered.reason.find("relocalized"), std::string::npos);
}

TEST(StaticMap, MissingMapFailsClosed) {
  StaticMap map;
  std::string reason;
  EXPECT_FALSE(map.load("/tmp/fast_lio_global_localization_missing_map.pcd",
                        "/tmp/fast_lio_global_localization_missing_map.yaml",
                        "test_map", "map", 0.3, 0.08,
                        std::vector<ExclusionBox>(), Eigen::Isometry3d::Identity(), &reason));
  EXPECT_FALSE(reason.empty());
}

TEST(MapCalibration, LoadsBoundRigidTransform) {
  const std::string calibration_path = temporaryPath("_calibration.yaml");
  {
    std::ofstream output(calibration_path);
    output << "schema_version: 1\n"
           << "map_id: test_map\n"
           << "pcd_sha256: " << std::string(64, 'a') << "\n"
           << "raw_frame: map\n"
           << "field_frame: field\n"
           << "T_field_map:\n"
           << "  translation: [1.0, 2.0, 3.0]\n"
           << "  quaternion: [0.0, 0.0, 0.0, 1.0]\n"
           << "calibration_point_count: 4\n"
           << "calibration_rmse_m: 0.02\n";
  }
  MapCalibration calibration;
  std::string reason;
  ASSERT_TRUE(calibration.load(calibration_path, "test_map", "map", &reason)) << reason;
  EXPECT_EQ(calibration.field_frame, "field");
  EXPECT_TRUE(calibration.field_from_map.translation().isApprox(Eigen::Vector3d(1.0, 2.0, 3.0)));

  MapCalibration mismatched;
  EXPECT_FALSE(mismatched.load(calibration_path, "wrong_map", "map", &reason));
  std::remove(calibration_path.c_str());
}

TEST(StaticMap, RequiresMatchingMetadataAndPcdHash) {
  const std::string pcd_path = temporaryPath("_map.pcd");
  const std::string metadata_path = temporaryPath("_map.metadata.yaml");
  PointCloud::Ptr cloud = makeRoomMap();
  ASSERT_EQ(pcl::io::savePCDFileBinary(pcd_path, *cloud), 0);
  std::string digest;
  std::string reason;
  ASSERT_TRUE(StaticMap::computeFileSha256(pcd_path, &digest, &reason)) << reason;
  writeMetadata(metadata_path, digest);

  StaticMap map;
  EXPECT_TRUE(map.load(pcd_path, metadata_path, "test_map", "map", 0.3, 0.08,
                       std::vector<ExclusionBox>(), Eigen::Isometry3d::Identity(), &reason))
      << reason;
  EXPECT_EQ(map.metadata().map_id, "test_map");

  writeMetadata(metadata_path, std::string(64, '0'));
  StaticMap mismatched;
  EXPECT_FALSE(mismatched.load(pcd_path, metadata_path, "test_map", "map", 0.3, 0.08,
                               std::vector<ExclusionBox>(), Eigen::Isometry3d::Identity(),
                               &reason));
  EXPECT_NE(reason.find("SHA256"), std::string::npos);
  std::remove(pcd_path.c_str());
  std::remove(metadata_path.c_str());
}

}  // namespace fast_lio_global_localization

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
