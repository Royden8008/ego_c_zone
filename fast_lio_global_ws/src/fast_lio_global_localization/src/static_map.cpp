#include "fast_lio_global_localization/static_map.hpp"

#include <array>
#include <algorithm>
#include <cmath>
#include <cctype>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

#include <openssl/sha.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

namespace fast_lio_global_localization {
namespace {

std::string lowerCase(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
  return value;
}

bool loadMetadata(const std::string& path, MapMetadata* metadata, std::string* reason) {
  if (!metadata) return false;
  if (path.empty()) {
    if (reason) *reason = "map metadata path is empty";
    return false;
  }
  try {
    const YAML::Node root = YAML::LoadFile(path);
    const std::array<const char*, 7> required = {
        "schema_version", "map_id", "pcd_sha256", "frame_id", "units",
        "gravity_aligned", "origin_description"};
    for (const char* key : required) {
      if (!root[key]) {
        if (reason) *reason = std::string("map metadata is missing required field: ") + key;
        return false;
      }
    }
    metadata->schema_version = root["schema_version"].as<int>();
    metadata->map_id = root["map_id"].as<std::string>();
    metadata->pcd_sha256 = lowerCase(root["pcd_sha256"].as<std::string>());
    metadata->frame_id = root["frame_id"].as<std::string>();
    metadata->units = root["units"].as<std::string>();
    metadata->gravity_aligned = root["gravity_aligned"].as<bool>();
    metadata->origin_description = root["origin_description"].as<std::string>();
  } catch (const std::exception& exception) {
    if (reason) *reason = "failed to parse map metadata: " + std::string(exception.what());
    return false;
  }
  return true;
}

bool validSha256(const std::string& digest) {
  return digest.size() == SHA256_DIGEST_LENGTH * 2 &&
         std::all_of(digest.begin(), digest.end(), [](unsigned char character) {
           return std::isxdigit(character) != 0;
         });
}

}  // namespace

bool StaticMap::computeFileSha256(const std::string& path, std::string* digest,
                                  std::string* reason) {
  if (!digest) return false;
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    if (reason) *reason = "failed to open map for SHA256: " + path;
    return false;
  }

  SHA256_CTX context;
  if (SHA256_Init(&context) != 1) {
    if (reason) *reason = "failed to initialize SHA256";
    return false;
  }
  std::array<char, 64 * 1024> buffer{};
  while (input.good()) {
    input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const std::streamsize count = input.gcount();
    if (count > 0 && SHA256_Update(&context, buffer.data(), static_cast<std::size_t>(count)) != 1) {
      if (reason) *reason = "failed while computing map SHA256";
      return false;
    }
  }
  if (!input.eof()) {
    if (reason) *reason = "I/O error while computing map SHA256";
    return false;
  }

  std::array<unsigned char, SHA256_DIGEST_LENGTH> hash{};
  if (SHA256_Final(hash.data(), &context) != 1) {
    if (reason) *reason = "failed to finalize map SHA256";
    return false;
  }
  std::ostringstream stream;
  stream << std::hex << std::setfill('0');
  for (const unsigned char byte : hash) stream << std::setw(2) << static_cast<int>(byte);
  *digest = stream.str();
  return true;
}

PointCloud::Ptr StaticMap::voxelized(const PointCloud::ConstPtr& input, double leaf_size_m) {
  PointCloud::Ptr output(new PointCloud);
  if (!input || input->empty() || leaf_size_m <= 0.0) return output;
  pcl::VoxelGrid<PointT> voxel;
  voxel.setInputCloud(input);
  voxel.setLeafSize(static_cast<float>(leaf_size_m), static_cast<float>(leaf_size_m),
                    static_cast<float>(leaf_size_m));
  voxel.filter(*output);
  return output;
}

PointCloud::Ptr StaticMap::crop(const PointCloud::ConstPtr& input, const Eigen::Vector3d& center,
                                double radius_xy_m, double radius_z_m) {
  PointCloud::Ptr output(new PointCloud);
  if (!input || input->empty() || radius_xy_m <= 0.0 || radius_z_m <= 0.0) return output;
  pcl::CropBox<PointT> crop_filter;
  crop_filter.setInputCloud(input);
  crop_filter.setMin(Eigen::Vector4f(static_cast<float>(center.x() - radius_xy_m),
                                    static_cast<float>(center.y() - radius_xy_m),
                                    static_cast<float>(center.z() - radius_z_m), 1.0F));
  crop_filter.setMax(Eigen::Vector4f(static_cast<float>(center.x() + radius_xy_m),
                                    static_cast<float>(center.y() + radius_xy_m),
                                    static_cast<float>(center.z() + radius_z_m), 1.0F));
  crop_filter.filter(*output);
  return output;
}

bool StaticMap::load(const std::string& path, const std::string& metadata_path,
                     const std::string& expected_map_id, const std::string& expected_frame_id,
                     double coarse_voxel_m, double fine_voxel_m,
                     const std::vector<ExclusionBox>& exclusions,
                     const Eigen::Isometry3d& target_from_raw, std::string* reason) {
  if (path.empty()) {
    if (reason) *reason = "map_path is empty";
    return false;
  }
  MapMetadata metadata;
  if (!loadMetadata(metadata_path, &metadata, reason)) return false;
  if (metadata.schema_version != 1) {
    if (reason) *reason = "unsupported map metadata schema_version; expected 1";
    return false;
  }
  if (expected_map_id.empty() || metadata.map_id != expected_map_id) {
    if (reason) *reason = "map_id does not match configured expected_map_id";
    return false;
  }
  if (expected_frame_id.empty() || metadata.frame_id != expected_frame_id) {
    if (reason) *reason = "map metadata frame_id does not match configured map_frame";
    return false;
  }
  if (metadata.units != "meter") {
    if (reason) *reason = "map metadata units must be exactly 'meter'";
    return false;
  }
  if (!metadata.gravity_aligned) {
    if (reason) *reason = "map metadata must declare gravity_aligned=true";
    return false;
  }
  if (metadata.origin_description.empty()) {
    if (reason) *reason = "map metadata origin_description must not be empty";
    return false;
  }
  if (!validSha256(metadata.pcd_sha256)) {
    if (reason) *reason = "map metadata pcd_sha256 is not a 64-character hexadecimal digest";
    return false;
  }
  std::string actual_sha256;
  if (!computeFileSha256(path, &actual_sha256, reason)) return false;
  if (actual_sha256 != metadata.pcd_sha256) {
    if (reason) *reason = "PCD SHA256 does not match map metadata";
    return false;
  }
  pcl::PointCloud<pcl::PointXYZ>::Ptr loaded_xyz(new pcl::PointCloud<pcl::PointXYZ>);
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(path, *loaded_xyz) != 0) {
    if (reason) *reason = "failed to load PCD map: " + path;
    return false;
  }
  PointCloud::Ptr loaded(new PointCloud);
  loaded->reserve(loaded_xyz->size());
  for (const pcl::PointXYZ& source : loaded_xyz->points) {
    PointT point;
    point.x = source.x;
    point.y = source.y;
    point.z = source.z;
    point.intensity = 0.0F;
    loaded->push_back(point);
  }
  std::vector<int> valid_indices;
  pcl::removeNaNFromPointCloud(*loaded, *loaded, valid_indices);
  if (loaded->empty()) {
    if (reason) *reason = "PCD map contains no finite points: " + path;
    return false;
  }
  if (!exclusions.empty()) {
    PointCloud::Ptr filtered(new PointCloud);
    filtered->reserve(loaded->size());
    for (const PointT& point : loaded->points) {
      const Eigen::Vector3d position(point.x, point.y, point.z);
      bool excluded = false;
      for (const ExclusionBox& box : exclusions) {
        if ((position.array() >= box.minimum.array()).all() &&
            (position.array() <= box.maximum.array()).all()) {
          excluded = true;
          break;
        }
      }
      if (!excluded) filtered->push_back(point);
    }
    loaded = filtered;
    if (loaded->empty()) {
      if (reason) *reason = "all map points were removed by exclusion boxes";
      return false;
    }
  }
  if (!(fine_voxel_m > 0.0) || !(coarse_voxel_m >= fine_voxel_m)) {
    if (reason) *reason = "invalid map voxel sizes; require coarse_voxel >= fine_voxel > 0";
    return false;
  }
  if (!target_from_raw.matrix().allFinite()) {
    if (reason) *reason = "map coordinate calibration contains non-finite values";
    return false;
  }
  for (PointT& point : loaded->points) {
    const Eigen::Vector3d transformed =
        target_from_raw * Eigen::Vector3d(point.x, point.y, point.z);
    point.x = static_cast<float>(transformed.x());
    point.y = static_cast<float>(transformed.y());
    point.z = static_cast<float>(transformed.z());
  }

  raw_size_ = loaded->size();
  coarse_ = voxelized(loaded, coarse_voxel_m);
  fine_ = voxelized(loaded, fine_voxel_m);
  if (coarse_->empty() || fine_->empty()) {
    if (reason) *reason = "map downsampling produced an empty cloud";
    return false;
  }
  metadata_ = metadata;
  return true;
}

PointCloud::Ptr StaticMap::cropCoarse(const Eigen::Vector3d& center, double radius_xy_m,
                                      double radius_z_m) const {
  return crop(coarse_, center, radius_xy_m, radius_z_m);
}

PointCloud::Ptr StaticMap::cropFine(const Eigen::Vector3d& center, double radius_xy_m,
                                    double radius_z_m) const {
  return crop(fine_, center, radius_xy_m, radius_z_m);
}

std::size_t StaticMap::rawSize() const { return raw_size_; }
std::size_t StaticMap::coarseSize() const { return coarse_->size(); }
std::size_t StaticMap::fineSize() const { return fine_->size(); }
const MapMetadata& StaticMap::metadata() const { return metadata_; }

}  // namespace fast_lio_global_localization
