#pragma once
#include <Eigen/Geometry>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
namespace bev_scene {
using PointType = pcl::PointXYZINormal;
using PointTypeRGB = pcl::PointXYZRGB;
using PointCloudXYZI = pcl::PointCloud<PointType>;
using PointCloudXYZRGB = pcl::PointCloud<PointTypeRGB>;
struct FramePose {
  Eigen::Matrix3d rot_end = Eigen::Matrix3d::Identity();
  Eigen::Vector3d pos_end = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity = -Eigen::Vector3d::UnitZ();
};
class SE3 {
  Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d t_ = Eigen::Vector3d::Zero();
public:
  SE3() = default;
  SE3(const Eigen::Quaterniond& q, const Eigen::Vector3d& t): q_(q.normalized()), t_(t) {}
  Eigen::Matrix3d rotation_matrix() const { return q_.toRotationMatrix(); }
  const Eigen::Quaterniond& unit_quaternion() const { return q_; }
  const Eigen::Vector3d& translation() const { return t_; }
  SE3 inverse() const { return {q_.conjugate(), q_.conjugate()*(-t_)}; }
  SE3 operator*(const SE3& b) const { return {q_*b.q_, q_*b.t_+t_}; }
};
struct TrajPose { double timestamp; SE3 corrected_pose; };
struct LoopClosureConfig {
  double bev_resolution = 0.2;
  int bev_size = 200;
  int keyframe_interval = 10;
  int min_frames_between_loops = 30;
  double check_area_radius = 10.0;
  int frames_cooldown_after_loop = 200;
  int accumulate_frames = 5;
  char projection_axis = 'z';
  double GICPMaxCorrespondenceDistance = 0.5;
  bool use_visual_features = true;
  double lidar_confidence_boost = 1.0;
  double loop_detection_threshold = 0.6;
  int top_n_candidates = 10;
  double uncertainty_epsilon = 1e-6;
  double fusion_agree_bonus = 0.15;
  double fusion_sharp_gain = 1.5;
  // 0 legacy, 1 LiDAR-only, 2 amplify-only, 3 bidirectional logit
  int fusion_mode = 3;
  double opp_gamma_c = 4.0;
  double gate_lam_pos = 5.0;
  double gate_lam_neg = 10.0;
  double gate_q0 = 0.35;
  int align_k = 60;
};
} // namespace bev_scene
