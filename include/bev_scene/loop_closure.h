#ifndef BEV_SCENE_LOOP_CLOSURE_H
#define BEV_SCENE_LOOP_CLOSURE_H

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "bev_scene/types.h"
#include "bev_scene/loop_detection.h"
#include "bev_scene/pose_graph.h"

namespace bev_scene {

namespace loop {

struct LoopParams {
  double odom_sigma_t = 0.02;        // odometry edge: translation std (m) ...
  double odom_sigma_t_per_m = 0.005; // ... + per metre travelled between the keyframes
  double odom_sigma_r_deg = 0.2;     // odometry edge: rotation std (deg)
  double loop_sigma_t = 0.1;         // loop edge (GICP): translation std (m)
  double loop_sigma_r_deg = 1.0;     // loop edge: rotation std (deg)
  double loop_huber_delta = 0.0;     // Huber loss of loop edges (whitened); 0: none (loops are GICP-verified)
  double odom_huber_delta = 3.0;     // Huber loss of odometry edges (whitened): odometry jumps yield to loops
  int pgo_iterations = 100;
  double gicp_voxel = 0.25;          // voxel of the GICP clouds kept per keyframe (m); 0: full detection scan
  double gicp_inlier_radius = 0.3;   // m
  double gicp_min_inlier_ratio = 0.5;
  double gicp_max_inlier_rmse = 0.2;   // m (the GICP clouds are voxelised: ~0.15 m when aligned)
  double gicp_max_fitness = 0.0;     // PCL fitness limit; 0: not used
  double min_loop_path = 10.0;
  double min_loop_excursion = 10.0;
  double max_correction_t = 20.0;    // larger GICP corrections are rejected (m, deg)
  double max_correction_r_deg = 60.0;
  double drift_t_base = 0.5;         // m
  double drift_t_per_m = 0.02;       // m per m
  double drift_r_base_deg = 3.0;    // yaw (rotation about gravity)
  double drift_r_per_m_deg = 0.1;
  double drift_tilt_base_deg = 1.0;
  double drift_tilt_per_m_deg = 0.005;
  double drift_z_base = 0.3;         // m
  double drift_z_per_m = 0.01;       // m per m
  double loop_sigma_tilt_deg = 10.0;
  double loop_max_chi2 = 16.81;      // 99 % of chi2(6)
  double accumulate_max_distance = 20.0;   // detection scans farther from the keyframe are dropped
  bool save_keyframes = true;        // submaps on disk
  double map_viz_resolution = 0.3;   // voxel of globalMap() (m); <= 0: no map
  int map_viz_every = 5;             // rebuild globalMap() every n keyframes (and after a loop)

};

struct KeyframePose {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  int id = 0;
  double t = 0.0;
  SE3 odom;        // odometry ("camera_init")
  SE3 corrected;   // optimised ("map")
};

struct LoopInfo {
  int query_id = -1, match_id = -1;
  double t_query = 0.0, t_match = 0.0;
  double score = 0.0;      // fused detection score
  double fitness = 0.0;    // GICP inlier RMSE (m)
  double inlier_ratio = 0.0;
  double correction_t = 0.0, correction_r_deg = 0.0;   // GICP correction at the query (displacement, angle)
  double correction_dz = 0.0, correction_tilt_deg = 0.0, correction_yaw_deg = 0.0;   // w.r.t. gravity
};

class LoopClosureModule {
public:
  LoopClosureModule(const LoopClosureConfig& config, const LoopParams& params, const std::string& out_dir);
  ~LoopClosureModule();

  // Supply world-frame clouds and the body-to-world pose from a single producer.
  void processColorFrame(const FramePose& state, const PointCloudXYZI::Ptr& lidar_scan,
                         const PointCloudXYZRGB::Ptr& color_cloud, double timestamp);
  bool isHealthy();
  // Drain queued frames and save final results.
  void stop();
  std::vector<TrajPose, Eigen::aligned_allocator<TrajPose>> trajectoryPoses();

  uint64_t version() const { return version_.load(); }   // changes with every keyframe / optimisation
  SE3 mapToOdom() const;                                  // X_map = mapToOdom() X_odom
  std::vector<KeyframePose, Eigen::aligned_allocator<KeyframePose>> keyframes() const;
  std::vector<LoopInfo> loops() const;
  PointCloudXYZRGB::Ptr globalMap() const;                // map frame, downsampled; null before the first
  const std::string& outputDir() const { return out_dir_; }

private:
  struct FrameRecord {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double t;
    SE3 odom;
    int keyframe;
    size_t geo_count, rgb_count;
  };
  using FrameList = std::vector<FrameRecord, Eigen::aligned_allocator<FrameRecord>>;
  FrameList snapshotFrames();
  std::vector<TrajPose, Eigen::aligned_allocator<TrajPose>> correctFrames(const FrameList& frames);
  struct RecentFrame {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    SE3 odom;
    PointCloudXYZI::Ptr geo;
    PointCloudXYZRGB::Ptr rgb;
  };
  struct Job {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    int id;
    double t;
    SE3 odom;
    Eigen::Vector3d gravity;   // unit gravity direction in the odometry frame
    PointCloudXYZI::Ptr det_world;
    PointCloudXYZRGB::Ptr det_rgb_world;
    std::vector<PointCloudXYZI::Ptr> geo_world;    // submap frames
    std::vector<PointCloudXYZRGB::Ptr> rgb_world;
  };
  struct Keyframe {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    int id;
    double t;
    SE3 odom;
    Eigen::Vector3d gravity;
    PointCloudXYZI::Ptr det_body;
    std::shared_ptr<BevDescriptor> descriptor;
    std::vector<PointCloudXYZRGB::Ptr> viz_frames;
  };

  void enqueueKeyframe(double t, const SE3& odom);   // odometry thread, frame_mtx_ held
  void workerLoop();
  void processJob(Job& job);
  bool detectLoop(const Keyframe& query, int& match_id, SE3& z_match_query, LoopInfo& info);
  void updateEstimates();      // after an optimisation, state_mtx_ not held
  Eigen::Vector3d mapGravity(const Eigen::Vector3d& g_odom) const;   // unit gravity in the map frame (worker)
  Eigen::Matrix<double, 6, 6> loopSqrtInfo(const SE3& match_pose, const Eigen::Vector3d& g_map) const;
  void rebuildGlobalMap();
  void writeOutputs();

  LoopClosureConfig config_;
  LoopParams params_;
  std::string out_dir_;
  LoopDetector detector_;

  std::mutex frame_mtx_;
  std::vector<FrameRecord, Eigen::aligned_allocator<FrameRecord>> frames_;
  std::deque<RecentFrame, Eigen::aligned_allocator<RecentFrame>> recent_;
  std::vector<PointCloudXYZI::Ptr> pending_geo_;
  std::vector<PointCloudXYZRGB::Ptr> pending_rgb_;
  int frames_since_keyframe_ = 0;
  int next_keyframe_id_ = 0;
  SE3 last_odom_;
  double last_t_ = 0.0;
  Eigen::Vector3d last_gravity_ = Eigen::Vector3d(0, 0, -1);

  std::mutex queue_mtx_;
  std::condition_variable queue_cv_;
  std::deque<Job> queue_;
  bool stopping_ = false;
  std::thread worker_;
  std::atomic<bool> stopped_{false};

  PoseGraph graph_;
  std::vector<Keyframe, Eigen::aligned_allocator<Keyframe>> keyframes_;   // worker only
  std::vector<double> path_length_;   // odometry path from keyframe 0 (worker only)
  int cooldown_keyframes_ = 0;
  mutable std::mutex state_mtx_;
  std::vector<KeyframePose, Eigen::aligned_allocator<KeyframePose>> estimates_;
  std::vector<LoopInfo> loops_;
  SE3 map_T_odom_;
  PointCloudXYZRGB::Ptr global_map_;
  std::atomic<uint64_t> version_{0};
};

}  // namespace loop
}  // namespace bev_scene

#endif  // BEV_SCENE_LOOP_CLOSURE_H
