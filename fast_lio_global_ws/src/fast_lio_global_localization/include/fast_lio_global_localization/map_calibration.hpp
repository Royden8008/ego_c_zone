#pragma once

#include <string>

#include <Eigen/Geometry>

namespace fast_lio_global_localization {

struct MapCalibration {
  int schema_version = 0;
  std::string map_id;
  std::string pcd_sha256;
  std::string raw_frame;
  std::string field_frame;
  Eigen::Isometry3d field_from_map = Eigen::Isometry3d::Identity();
  int calibration_point_count = 0;
  double calibration_rmse_m = 0.0;

  bool load(const std::string& path, const std::string& expected_map_id,
            const std::string& expected_raw_frame, std::string* reason);
};

}  // namespace fast_lio_global_localization
