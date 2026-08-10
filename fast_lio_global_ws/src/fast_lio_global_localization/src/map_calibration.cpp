#include "fast_lio_global_localization/map_calibration.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <exception>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace fast_lio_global_localization {
namespace {

bool validSha256(const std::string& digest) {
  return digest.size() == 64 &&
         std::all_of(digest.begin(), digest.end(), [](unsigned char character) {
           return std::isxdigit(character) != 0;
         });
}

bool readVector(const YAML::Node& node, std::size_t size, std::vector<double>* values) {
  if (!values || !node || !node.IsSequence() || node.size() != size) return false;
  values->clear();
  values->reserve(size);
  for (std::size_t index = 0; index < size; ++index) {
    const double value = node[index].as<double>();
    if (!std::isfinite(value)) return false;
    values->push_back(value);
  }
  return true;
}

}  // namespace

bool MapCalibration::load(const std::string& path, const std::string& expected_map_id,
                          const std::string& expected_raw_frame, std::string* reason) {
  if (path.empty()) {
    if (reason) *reason = "map calibration path is empty";
    return false;
  }
  try {
    const YAML::Node root = YAML::LoadFile(path);
    const std::array<const char*, 8> required = {
        "schema_version", "map_id", "pcd_sha256", "raw_frame", "field_frame",
        "T_field_map", "calibration_point_count", "calibration_rmse_m"};
    for (const char* key : required) {
      if (!root[key]) {
        if (reason) *reason = std::string("map calibration is missing required field: ") + key;
        return false;
      }
    }

    schema_version = root["schema_version"].as<int>();
    map_id = root["map_id"].as<std::string>();
    pcd_sha256 = root["pcd_sha256"].as<std::string>();
    raw_frame = root["raw_frame"].as<std::string>();
    field_frame = root["field_frame"].as<std::string>();
    calibration_point_count = root["calibration_point_count"].as<int>();
    calibration_rmse_m = root["calibration_rmse_m"].as<double>();

    if (schema_version != 1) {
      if (reason) *reason = "unsupported map calibration schema_version; expected 1";
      return false;
    }
    if (map_id != expected_map_id) {
      if (reason) *reason = "calibration map_id does not match configured expected_map_id";
      return false;
    }
    if (!validSha256(pcd_sha256)) {
      if (reason) *reason = "calibration pcd_sha256 is not a valid SHA256 digest";
      return false;
    }
    if (raw_frame != expected_raw_frame) {
      if (reason) *reason = "calibration raw_frame does not match map metadata frame";
      return false;
    }
    if (field_frame.empty() || field_frame == raw_frame) {
      if (reason) *reason = "calibration field_frame must be non-empty and differ from raw_frame";
      return false;
    }
    if (calibration_point_count < 3 || !std::isfinite(calibration_rmse_m) ||
        calibration_rmse_m < 0.0) {
      if (reason) *reason = "calibration point count or RMSE is invalid";
      return false;
    }

    const YAML::Node transform = root["T_field_map"];
    std::vector<double> translation;
    std::vector<double> quaternion;
    if (!transform || !readVector(transform["translation"], 3, &translation) ||
        !readVector(transform["quaternion"], 4, &quaternion)) {
      if (reason) *reason = "T_field_map requires finite translation[3] and quaternion[4]";
      return false;
    }
    Eigen::Quaterniond rotation(quaternion[3], quaternion[0], quaternion[1], quaternion[2]);
    const double quaternion_norm = rotation.norm();
    if (!std::isfinite(quaternion_norm) || std::abs(quaternion_norm - 1.0) > 1e-3) {
      if (reason) *reason = "T_field_map quaternion must be normalized";
      return false;
    }
    rotation.normalize();
    field_from_map = Eigen::Isometry3d::Identity();
    field_from_map.linear() = rotation.toRotationMatrix();
    field_from_map.translation() =
        Eigen::Vector3d(translation[0], translation[1], translation[2]);
  } catch (const std::exception& exception) {
    if (reason) *reason = "failed to parse map calibration: " + std::string(exception.what());
    return false;
  }
  return true;
}

}  // namespace fast_lio_global_localization
