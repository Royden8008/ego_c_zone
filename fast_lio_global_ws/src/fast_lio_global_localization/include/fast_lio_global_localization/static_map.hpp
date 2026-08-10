#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fast_lio_global_localization {

using PointT = pcl::PointXYZI;
using PointCloud = pcl::PointCloud<PointT>;

struct ExclusionBox {
  Eigen::Vector3d minimum = Eigen::Vector3d::Zero();
  Eigen::Vector3d maximum = Eigen::Vector3d::Zero();
};

struct MapMetadata {
  int schema_version = 0;
  std::string map_id;
  std::string pcd_sha256;
  std::string frame_id;
  std::string units;
  bool gravity_aligned = false;
  std::string origin_description;
};

class StaticMap {
 public:
  bool load(const std::string& path, const std::string& metadata_path,
            const std::string& expected_map_id, const std::string& expected_frame_id,
            double coarse_voxel_m, double fine_voxel_m,
            const std::vector<ExclusionBox>& exclusions,
            const Eigen::Isometry3d& target_from_raw, std::string* reason);

  static bool computeFileSha256(const std::string& path, std::string* digest,
                                std::string* reason);

  PointCloud::Ptr cropCoarse(const Eigen::Vector3d& center, double radius_xy_m, double radius_z_m) const;
  PointCloud::Ptr cropFine(const Eigen::Vector3d& center, double radius_xy_m, double radius_z_m) const;

  std::size_t rawSize() const;
  std::size_t coarseSize() const;
  std::size_t fineSize() const;
  const MapMetadata& metadata() const;

 private:
  static PointCloud::Ptr voxelized(const PointCloud::ConstPtr& input, double leaf_size_m);
  static PointCloud::Ptr crop(const PointCloud::ConstPtr& input, const Eigen::Vector3d& center,
                              double radius_xy_m, double radius_z_m);

  std::size_t raw_size_ = 0;
  MapMetadata metadata_;
  PointCloud::Ptr coarse_{new PointCloud};
  PointCloud::Ptr fine_{new PointCloud};
};

}  // namespace fast_lio_global_localization
