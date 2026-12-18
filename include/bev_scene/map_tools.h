// Point-cloud helpers of the loop-closure back end and the map export:
// rigid transforms and a hash-based voxel filter (no extent limit, unlike
// pcl::VoxelGrid whose int voxel index overflows on km-scale maps with a small
// leaf). Points of a voxel are averaged (position, colour / intensity).
#ifndef BEV_SCENE_LOOP_MAP_TOOLS_H
#define BEV_SCENE_LOOP_MAP_TOOLS_H

#include <cmath>
#include <cstdint>
#include <unordered_map>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "bev_scene/types.h"

namespace bev_scene {
namespace loop {

template <typename PointT>
typename pcl::PointCloud<PointT>::Ptr transformCloud(const pcl::PointCloud<PointT>& in, const SE3& T)
{
  typename pcl::PointCloud<PointT>::Ptr out(new pcl::PointCloud<PointT>(in));
  const Eigen::Matrix3d R = T.rotation_matrix();
  const Eigen::Vector3d t = T.translation();
  for (auto& p : out->points) {
    const Eigen::Vector3d q = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
    p.x = static_cast<float>(q.x());
    p.y = static_cast<float>(q.y());
    p.z = static_cast<float>(q.z());
  }
  return out;
}

namespace detail {
inline uint64_t voxelKey(double x, double y, double z, double inv_res)
{
  // 21 bits per axis: +-2^20 voxels (+-52 km at 5 cm)
  const auto k = [inv_res](double v) {
    return static_cast<uint64_t>(static_cast<int64_t>(std::floor(v * inv_res)) + (int64_t(1) << 20)) & 0x1FFFFF;
  };
  return (k(x) << 42) | (k(y) << 21) | k(z);
}
struct VoxelAcc {
  double x = 0, y = 0, z = 0, a = 0, b = 0, c = 0;
  uint32_t n = 0;
};
inline void accumulate(VoxelAcc& v, const pcl::PointXYZRGB& p) { v.a += p.r; v.b += p.g; v.c += p.b; }
inline void accumulate(VoxelAcc& v, const pcl::PointXYZINormal& p) { v.a += p.intensity; }
inline void accumulate(VoxelAcc& v, const pcl::PointXYZI& p) { v.a += p.intensity; }
inline void finish(const VoxelAcc& v, pcl::PointXYZRGB& p)
{
  p.r = static_cast<uint8_t>(v.a / v.n + 0.5);
  p.g = static_cast<uint8_t>(v.b / v.n + 0.5);
  p.b = static_cast<uint8_t>(v.c / v.n + 0.5);
}
inline void finish(const VoxelAcc& v, pcl::PointXYZINormal& p) { p.intensity = static_cast<float>(v.a / v.n); }
inline void finish(const VoxelAcc& v, pcl::PointXYZI& p) { p.intensity = static_cast<float>(v.a / v.n); }
}  // namespace detail

// Incremental voxel filter: add clouds, then take the averaged points.
template <typename PointT>
class VoxelHashFilter {
public:
  explicit VoxelHashFilter(double resolution) : inv_res_(1.0 / resolution) {}

  void add(const pcl::PointCloud<PointT>& cloud)
  {
    for (const auto& p : cloud.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      detail::VoxelAcc& v = voxels_[detail::voxelKey(p.x, p.y, p.z, inv_res_)];
      v.x += p.x; v.y += p.y; v.z += p.z;
      detail::accumulate(v, p);
      ++v.n;
    }
  }

  typename pcl::PointCloud<PointT>::Ptr result() const
  {
    typename pcl::PointCloud<PointT>::Ptr out(new pcl::PointCloud<PointT>());
    out->reserve(voxels_.size());
    for (const auto& kv : voxels_) {
      const detail::VoxelAcc& v = kv.second;
      PointT p;
      p.x = static_cast<float>(v.x / v.n);
      p.y = static_cast<float>(v.y / v.n);
      p.z = static_cast<float>(v.z / v.n);
      detail::finish(v, p);
      out->push_back(p);
    }
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    return out;
  }

  size_t size() const { return voxels_.size(); }

private:
  double inv_res_;
  std::unordered_map<uint64_t, detail::VoxelAcc> voxels_;
};

template <typename PointT>
typename pcl::PointCloud<PointT>::Ptr voxelDownsample(const pcl::PointCloud<PointT>& in, double resolution)
{
  VoxelHashFilter<PointT> f(resolution);
  f.add(in);
  return f.result();
}

}  // namespace loop
}  // namespace bev_scene

#endif  // BEV_SCENE_LOOP_MAP_TOOLS_H
