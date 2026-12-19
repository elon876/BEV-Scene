#include "bev_scene/loop_closure.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>

#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>

#include "bev_scene/log.h"
#include "bev_scene/map_tools.h"

namespace fs = std::filesystem;

namespace bev_scene {
namespace loop {

namespace {

constexpr double kDeg = M_PI / 180.0;

double rotationDeg(const SE3& T) { return 2.0 * std::acos(std::min(1.0, std::abs(T.unit_quaternion().w()))) / kDeg; }

SE3 blend(const SE3& a, const SE3& b, double r)
{
  return SE3(a.unit_quaternion().slerp(r, b.unit_quaternion()), (1.0 - r) * a.translation() + r * b.translation());
}

void writePose(std::ostream& os, const SE3& T)
{
  const Eigen::Quaterniond q = T.unit_quaternion();
  os << T.translation().x() << " " << T.translation().y() << " " << T.translation().z() << " " << q.x() << " "
     << q.y() << " " << q.z() << " " << q.w();
}

template <typename PointT>
typename pcl::PointCloud<PointT>::Ptr concat(const std::vector<typename pcl::PointCloud<PointT>::Ptr>& clouds,
                                             const SE3* to_body)
{
  typename pcl::PointCloud<PointT>::Ptr out(new pcl::PointCloud<PointT>());
  for (const auto& c : clouds) {
    if (!c || c->empty()) continue;
    if (to_body) *out += *transformCloud(*c, *to_body);
    else *out += *c;
  }
  return out;
}

}  // namespace

LoopClosureModule::LoopClosureModule(const LoopClosureConfig& config, const LoopParams& params,
                                     const std::string& out_dir)
    : config_(config), params_(params), out_dir_(out_dir), detector_(config)
{
  if (!out_dir_.empty() && out_dir_.back() != '/') out_dir_ += '/';
  if (out_dir_.empty() || !fs::create_directories(out_dir_))
    throw std::runtime_error("Expected a new output directory: " + out_dir_);
  fs::create_directory(out_dir_ + "keyframes");
  global_map_.reset();
  BEV_LOG_INFO("[LOOP] keyframe every %d frames, detection scan of %d frames, search radius %.1f m, "
              "loop gap >= %d frames, cooldown %d frames; outputs in %s",
              config_.keyframe_interval, config_.accumulate_frames, config_.check_area_radius,
              config_.min_frames_between_loops, config_.frames_cooldown_after_loop, out_dir_.c_str());
  worker_ = std::thread(&LoopClosureModule::workerLoop, this);
}

LoopClosureModule::~LoopClosureModule() { stop(); }

void LoopClosureModule::processColorFrame(const FramePose& state, const PointCloudXYZI::Ptr& lidar_scan,
                                          const PointCloudXYZRGB::Ptr& color_cloud, double timestamp)
{
  if (stopped_.load()) throw std::logic_error("Module already stopped");
  const SE3 odom(Eigen::Quaterniond(state.rot_end).normalized(), state.pos_end);
  // copies: the caller may reuse its clouds for the next frame
  PointCloudXYZI::Ptr geo(lidar_scan ? new PointCloudXYZI(*lidar_scan) : new PointCloudXYZI());
  PointCloudXYZRGB::Ptr rgb(color_cloud ? new PointCloudXYZRGB(*color_cloud) : new PointCloudXYZRGB());

  std::lock_guard<std::mutex> lock(frame_mtx_);
  frames_.push_back({timestamp, odom, next_keyframe_id_, geo->size(), rgb->size()});
  last_odom_ = odom;
  last_t_ = timestamp;
  if (state.gravity.norm() > 1e-3) last_gravity_ = state.gravity.normalized();
  recent_.push_back({odom, geo, rgb});
  while (static_cast<int>(recent_.size()) > std::max(1, config_.accumulate_frames)) recent_.pop_front();
  pending_geo_.push_back(geo);
  pending_rgb_.push_back(rgb);
  if (++frames_since_keyframe_ >= std::max(1, config_.keyframe_interval)) enqueueKeyframe(timestamp, odom);
}

void LoopClosureModule::enqueueKeyframe(double t, const SE3& odom)
{
  Job job;
  job.id = next_keyframe_id_++;
  job.t = t;
  job.odom = odom;
  job.gravity = last_gravity_;
  std::vector<PointCloudXYZI::Ptr> geo;
  std::vector<PointCloudXYZRGB::Ptr> rgb;
  for (const auto& f : recent_) {
    if ((f.odom.translation() - odom.translation()).norm() > params_.accumulate_max_distance) continue;
    geo.push_back(f.geo);
    rgb.push_back(f.rgb);
  }
  job.det_world = concat<PointType>(geo, nullptr);
  job.det_rgb_world = concat<PointTypeRGB>(rgb, nullptr);
  job.geo_world.swap(pending_geo_);
  job.rgb_world.swap(pending_rgb_);
  frames_since_keyframe_ = 0;
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    queue_.push_back(std::move(job));
  }
  queue_cv_.notify_one();
}

void LoopClosureModule::workerLoop()
{
  for (;;) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(queue_mtx_);
      queue_cv_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
      if (queue_.empty()) return;   // stopping, all keyframes done
      job = std::move(queue_.front());
      queue_.pop_front();
    }
    try {
      processJob(job);
    } catch (const std::exception& e) {
      BEV_LOG_ERROR("[LOOP] keyframe %d: %s", job.id, e.what());
    }
  }
}

void LoopClosureModule::processJob(Job& job)
{
  const SE3 to_body = job.odom.inverse();
  Keyframe kf;
  kf.id = job.id;
  kf.t = job.t;
  kf.odom = job.odom;
  kf.gravity = job.gravity;
  kf.det_body = transformCloud(*job.det_world, to_body);
  if (params_.gicp_voxel > 0) kf.det_body = voxelDownsample(*kf.det_body, params_.gicp_voxel);
  kf.descriptor = std::make_shared<BevDescriptor>(config_);
  if (!job.det_world->empty()) kf.descriptor->generateFromLidar(job.det_world);
  if (config_.use_visual_features && !job.det_rgb_world->empty()) kf.descriptor->processColoredPointCloud(job.det_rgb_world);

  if (params_.save_keyframes) {
    char name[32];
    std::snprintf(name, sizeof(name), "%06d", kf.id);
    const std::string base = out_dir_ + "keyframes/" + name;
    auto rgb = concat<PointTypeRGB>(job.rgb_world, &to_body);
    auto geo = concat<PointType>(job.geo_world, &to_body);
    if (!rgb->empty()) pcl::io::savePCDFileBinaryCompressed(base + "_rgb.pcd", *rgb);
    if (!geo->empty()) pcl::io::savePCDFileBinaryCompressed(base + "_geo.pcd", *geo);
  }
  if (params_.map_viz_resolution > 0) {
    for (size_t i = 0; i < job.geo_world.size(); ++i) {
      auto rgb = job.rgb_world[i];
      if (!rgb->empty()) {
        kf.viz_frames.push_back(voxelDownsample(*rgb, params_.map_viz_resolution));
      } else {
        auto geo = voxelDownsample(*job.geo_world[i], params_.map_viz_resolution);
        PointCloudXYZRGB::Ptr gray(new PointCloudXYZRGB);
        gray->reserve(geo->size());
        for (const auto& p : geo->points) {
          PointTypeRGB q;
          q.x = p.x; q.y = p.y; q.z = p.z;
          q.r = q.g = q.b = static_cast<uint8_t>(std::clamp(p.intensity, 0.f, 255.f));
          gray->push_back(q);
        }
        kf.viz_frames.push_back(gray);
      }
    }
  }

  SE3 initial;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    initial = map_T_odom_ * kf.odom;
  }
  graph_.addNode(initial);
  if (!keyframes_.empty()) {
    const Keyframe& prev = keyframes_.back();
    PoseGraphEdge e;
    e.i = prev.id;
    e.j = kf.id;
    e.z_ij = prev.odom.inverse() * kf.odom;
    const double sigma_t = params_.odom_sigma_t + params_.odom_sigma_t_per_m * e.z_ij.translation().norm();
    e.sqrt_info = PoseGraph::sqrtInfo(sigma_t, params_.odom_sigma_r_deg * kDeg);
    graph_.addEdge(e);
  }
  path_length_.push_back(keyframes_.empty() ? 0.0
                                            : path_length_.back() +
                                                  (kf.odom.translation() - keyframes_.back().odom.translation()).norm());
  keyframes_.push_back(kf);
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    KeyframePose kp;
    kp.id = kf.id;
    kp.t = kf.t;
    kp.odom = kf.odom;
    kp.corrected = initial;
    estimates_.push_back(kp);
  }

  bool optimized = false;
  if (cooldown_keyframes_ > 0) {
    --cooldown_keyframes_;
  } else {
    int match_id = -1;
    SE3 z_mq;
    LoopInfo info;
    if (detectLoop(keyframes_.back(), match_id, z_mq, info)) {
      PoseGraphEdge e;
      e.i = match_id;
      e.j = kf.id;
      e.z_ij = z_mq;
      e.sqrt_info = loopSqrtInfo(estimates_[match_id].corrected, mapGravity(kf.gravity));
      e.is_loop = true;
      std::vector<SE3> before(graph_.size());
      for (int i = 0; i < graph_.size(); ++i) before[i] = graph_.node(i);
      graph_.addEdge(e);
      const auto t0 = std::chrono::steady_clock::now();
      std::string report;
      bool ok = graph_.optimize(params_.pgo_iterations, params_.loop_huber_delta, params_.odom_huber_delta, &report);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      const double chi2 = ok ? graph_.chi2(e) : 0.0;
      if (ok && chi2 > params_.loop_max_chi2) {
        // the loop contradicts the odometry edges: drop it, back to the poses before
        BEV_LOG_INFO("[LOOP] loop %d -> %d rejected after optimisation: chi2 %.1f > %.1f", info.query_id,
                    info.match_id, chi2, params_.loop_max_chi2);
        graph_.removeLastEdge();
        for (int i = 0; i < graph_.size(); ++i) graph_.setNode(i, before[i]);
        ok = false;
        report.clear();
      }
      if (ok) {
        updateEstimates();
        {
          std::lock_guard<std::mutex> lock(state_mtx_);
          loops_.push_back(info);
        }
        optimized = true;
        cooldown_keyframes_ = config_.frames_cooldown_after_loop / std::max(1, config_.keyframe_interval);
        BEV_LOG_INFO("[LOOP] loop %zu: keyframe %d -> %d (score %.3f, GICP inliers %.0f%% rmse %.3f m, correction "
                    "%.3f m (vertical %.3f) / yaw %.2f tilt %.2f deg, chi2 %.2f); pose graph of %d keyframes, %zu "
                    "edges optimised in %.1f ms: %s",
                    loops_.size(), info.query_id, info.match_id, info.score, 100.0 * info.inlier_ratio, info.fitness,
                    info.correction_t, info.correction_dz, info.correction_yaw_deg, info.correction_tilt_deg, chi2,
                    graph_.size(), graph_.edges().size(), ms, report.c_str());
      } else if (!report.empty()) {
        BEV_LOG_WARN("[LOOP] pose graph optimisation failed: %s", report.c_str());
      }
    }
  }

  if (params_.map_viz_resolution > 0 && (optimized || kf.id % std::max(1, params_.map_viz_every) == 0))
    rebuildGlobalMap();
  if (optimized) writeOutputs();
  ++version_;
}

bool LoopClosureModule::detectLoop(const Keyframe& query, int& match_id, SE3& z_match_query, LoopInfo& info)
{
  // estimates_ is written by this thread only: no lock to read it here
  const int n = static_cast<int>(keyframes_.size());
  if (n < 10 || !query.descriptor || query.det_body->empty()) return false;
  const SE3 q_est = estimates_[query.id].corrected;

  std::vector<std::pair<double, int>> near;
  for (int j = 0; j < n - 1; ++j) {
    if ((query.id - j) * config_.keyframe_interval < config_.min_frames_between_loops) continue;
    if (path_length_[query.id] - path_length_[j] < params_.min_loop_path) continue;
    double excursion = 0.0;   // farthest odometry distance from the query since keyframe j
    for (int k = j; k < query.id && excursion < params_.min_loop_excursion; ++k)
      excursion = std::max(excursion, (keyframes_[k].odom.translation() - query.odom.translation()).norm());
    if (excursion < params_.min_loop_excursion) continue;
    const double d = (estimates_[j].corrected.translation() - q_est.translation()).norm();
    if (d <= config_.check_area_radius && keyframes_[j].descriptor && !keyframes_[j].det_body->empty())
      near.emplace_back(d, j);
  }
  if (near.empty()) return false;
  std::sort(near.begin(), near.end());
  if (near.size() > 5) near.resize(5);
  std::vector<LoopCandidate> candidates;
  for (const auto& c : near) candidates.push_back({keyframes_[c.second].id, keyframes_[c.second].descriptor});

  const double D_geom = query.descriptor->computeBEVGeometricObservability();
  const auto sim = detector_.computeTopNSimilarities(query.descriptor, candidates, config_.top_n_candidates);
  if (sim.lidar_scores.empty()) return false;
  const auto fusion = detector_.uncertaintyAwareFusion(sim, D_geom);
  if (fusion.fused_score < config_.loop_detection_threshold) return false;
  const int m = fusion.best_candidate_id;
  if (m < 0 || m >= n) return false;

  const SE3 m_est = estimates_[m].corrected;
  PointCloudXYZI::Ptr source = transformCloud(*query.det_body, q_est);
  PointCloudXYZI::Ptr target = transformCloud(*keyframes_[m].det_body, m_est);
  if (source->size() < 20 || target->size() < 20) return false;
  pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
  gicp.setMaxCorrespondenceDistance(config_.GICPMaxCorrespondenceDistance);
  gicp.setMaximumIterations(300);
  gicp.setTransformationEpsilon(1e-4);
  gicp.setEuclideanFitnessEpsilon(2.0);
  gicp.setRANSACOutlierRejectionThreshold(30.0);
  gicp.setInputSource(source);
  gicp.setInputTarget(target);
  PointCloudXYZI aligned;
  gicp.align(aligned);
  const double fitness = gicp.hasConverged() ? gicp.getFitnessScore() : -1.0;
  double inlier_ratio = 0.0, inlier_rmse = 0.0;
  if (gicp.hasConverged() && !aligned.empty()) {
    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(target);
    std::vector<int> idx(1);
    std::vector<float> d2(1);
    const double r2 = params_.gicp_inlier_radius * params_.gicp_inlier_radius;
    size_t inliers = 0;
    double sum = 0.0;
    for (const auto& p : aligned.points) {
      if (tree.nearestKSearch(p, 1, idx, d2) == 1 && d2[0] <= r2) {
        ++inliers;
        sum += d2[0];
      }
    }
    inlier_ratio = static_cast<double>(inliers) / aligned.size();
    inlier_rmse = inliers ? std::sqrt(sum / inliers) : 0.0;
  }
  if (!gicp.hasConverged() || inlier_ratio < params_.gicp_min_inlier_ratio ||
      inlier_rmse > params_.gicp_max_inlier_rmse ||
      (params_.gicp_max_fitness > 0 && fitness >= params_.gicp_max_fitness)) {
    BEV_LOG_INFO("[LOOP] candidate %d -> %d (score %.3f) rejected by GICP (converged %d, inliers %.0f%%, rmse %.3f m, "
                "fitness %.3f)",
                query.id, m, fusion.fused_score, gicp.hasConverged() ? 1 : 0, 100.0 * inlier_ratio, inlier_rmse,
                fitness);
    return false;
  }
  const Eigen::Matrix4d A = gicp.getFinalTransformation().cast<double>();
  const SE3 T(Eigen::Quaterniond(A.block<3, 3>(0, 0)).normalized(), A.block<3, 1>(0, 3));
  // The correction at the query (T rotates about the map origin: its translation
  // alone grows with the distance from the origin), split w.r.t. gravity.
  const Eigen::Vector3d g = mapGravity(query.gravity);
  const Eigen::Vector3d disp = T.rotation_matrix() * q_est.translation() + T.translation() - q_est.translation();
  const double t_mag = disp.norm(), r_deg = rotationDeg(T);
  const double dz = std::abs(disp.dot(g));
  const double tilt_deg = std::acos(std::min(1.0, std::max(-1.0, (T.rotation_matrix() * g).dot(g)))) / kDeg;
  const Eigen::AngleAxisd aa(T.rotation_matrix());
  const double yaw_deg = std::abs(aa.angle() * aa.axis().dot(g)) / kDeg;
  if (t_mag > params_.max_correction_t || r_deg > params_.max_correction_r_deg) {
    BEV_LOG_WARN("[LOOP] candidate %d -> %d rejected: correction too large (%.2f m, %.1f deg)", query.id, m, t_mag,
                r_deg);
    return false;
  }
  const double path = path_length_[query.id] - path_length_[m];
  const double max_t = params_.drift_t_base + params_.drift_t_per_m * path;
  const double max_r = params_.drift_r_base_deg + params_.drift_r_per_m_deg * path;
  const double max_z = params_.drift_z_base + params_.drift_z_per_m * path;
  const double max_tilt = params_.drift_tilt_base_deg + params_.drift_tilt_per_m_deg * path;
  if (t_mag > max_t || yaw_deg > max_r || dz > max_z || tilt_deg > max_tilt) {
    BEV_LOG_INFO("[LOOP] candidate %d -> %d (score %.3f, inliers %.0f%%) rejected: correction %.2f m (vertical %.2f) / "
                "yaw %.1f / tilt %.1f deg exceeds the odometry drift over %.1f m (%.2f m, vertical %.2f m, yaw %.1f, "
                "tilt %.1f deg)",
                query.id, m, fusion.fused_score, 100.0 * inlier_ratio, t_mag, dz, yaw_deg, tilt_deg, path, max_t,
                max_z, max_r, max_tilt);
    return false;
  }

  // measured query pose in the map frame: T q_est; edge Z = X_m^-1 X_q
  match_id = m;
  z_match_query = m_est.inverse() * T * q_est;
  info.query_id = query.id;
  info.match_id = m;
  info.t_query = query.t;
  info.t_match = keyframes_[m].t;
  info.score = fusion.fused_score;
  info.fitness = inlier_rmse;
  info.inlier_ratio = inlier_ratio;
  info.correction_t = t_mag;
  info.correction_r_deg = r_deg;
  info.correction_dz = dz;
  info.correction_tilt_deg = tilt_deg;
  info.correction_yaw_deg = yaw_deg;
  return true;
}

Eigen::Vector3d LoopClosureModule::mapGravity(const Eigen::Vector3d& g_odom) const
{
  return (map_T_odom_.rotation_matrix() * g_odom).normalized();
}

Eigen::Matrix<double, 6, 6> LoopClosureModule::loopSqrtInfo(const SE3& match_pose, const Eigen::Vector3d& g_map) const
{
  // translation isotropic; rotation residual (in the match frame) with the yaw
  // about gravity at loop_sigma_r_deg and the two tilt axes at loop_sigma_tilt_deg
  const Eigen::Vector3d gz = (match_pose.rotation_matrix().transpose() * g_map).normalized();
  const Eigen::Vector3d gx = gz.unitOrthogonal();
  const Eigen::Vector3d gy = gz.cross(gx);
  Eigen::Matrix3d B;
  B.row(0) = gx.transpose() / (params_.loop_sigma_tilt_deg * kDeg);
  B.row(1) = gy.transpose() / (params_.loop_sigma_tilt_deg * kDeg);
  B.row(2) = gz.transpose() / (params_.loop_sigma_r_deg * kDeg);
  Eigen::Matrix<double, 6, 6> s = Eigen::Matrix<double, 6, 6>::Zero();
  s.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() / params_.loop_sigma_t;
  s.bottomRightCorner<3, 3>() = B;
  return s;
}

void LoopClosureModule::updateEstimates()
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  for (auto& e : estimates_) e.corrected = graph_.node(e.id);
  const KeyframePose& last = estimates_.back();
  map_T_odom_ = last.corrected * last.odom.inverse();
}

void LoopClosureModule::rebuildGlobalMap()
{
  VoxelHashFilter<PointTypeRGB> filter(params_.map_viz_resolution);
  const auto frames = snapshotFrames();
  const auto poses = correctFrames(frames);
  size_t i = 0;
  for (const auto& kf : keyframes_) {
    for (const auto& scan : kf.viz_frames) {
      const auto correction = poses[i].corrected_pose * frames[i].odom.inverse();
      filter.add(*transformCloud(*scan, correction));
      ++i;
    }
  }
  PointCloudXYZRGB::Ptr map = filter.result();
  std::lock_guard<std::mutex> lock(state_mtx_);
  global_map_ = map;
}

void LoopClosureModule::stop()
{
  if (stopped_.exchange(true)) return;
  {
    std::lock_guard<std::mutex> lock(frame_mtx_);
    if (frames_since_keyframe_ > 0) enqueueKeyframe(last_t_, last_odom_);   // the frames since the last keyframe
  }
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    stopping_ = true;
  }
  queue_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  if (params_.map_viz_resolution > 0) rebuildGlobalMap();
  writeOutputs();
  ++version_;
  BEV_LOG_INFO("[LOOP] %zu keyframes, %zu loops; outputs in %s", keyframes_.size(), loops_.size(), out_dir_.c_str());
}

bool LoopClosureModule::isHealthy() { return !stopped_.load() && worker_.joinable(); }

void LoopClosureModule::writeOutputs()
{
  const auto kfs = keyframes();
  {
    std::ofstream f(out_dir_ + "keyframes.csv");
    f << "# id t odom(tx ty tz qx qy qz qw) corrected(tx ty tz qx qy qz qw)\n" << std::fixed << std::setprecision(12);
    for (const auto& k : kfs) {
      f << k.id << " " << k.t << " ";
      writePose(f, k.odom);
      f << " ";
      writePose(f, k.corrected);
      f << "\n";
    }
  }
  {
    std::ofstream f(out_dir_ + "loops.csv");
    f << "# query_id match_id t_query t_match score inlier_ratio inlier_rmse correction_t correction_r_deg "
         "correction_dz correction_yaw_deg correction_tilt_deg\n"
      << std::fixed << std::setprecision(6);
    for (const auto& l : loops())
      f << l.query_id << " " << l.match_id << " " << l.t_query << " " << l.t_match << " " << l.score << " "
        << l.inlier_ratio << " " << l.fitness << " " << l.correction_t << " " << l.correction_r_deg << " "
        << l.correction_dz << " " << l.correction_yaw_deg << " " << l.correction_tilt_deg << "\n";
  }
  {
    auto frames = snapshotFrames();
    while (!frames.empty() && frames.back().keyframe >= static_cast<int>(kfs.size())) frames.pop_back();
    const auto poses = correctFrames(frames);
    std::ofstream f(out_dir_ + "trajectory_corrected.txt");
    std::ofstream index(out_dir_ + "frames.csv");
    index << "# keyframe_id t geo_count rgb_count tx ty tz qx qy qz qw\n";
    index << std::fixed << std::setprecision(12);
    f << std::fixed << std::setprecision(12);
    for (size_t i = 0; i < frames.size(); ++i) {
      const auto& frame = frames[i];
      index << frame.keyframe << " " << frame.t << " " << frame.geo_count << " " << frame.rgb_count << " ";
      writePose(index, frame.odom);
      index << "\n";
      f << frame.t << " ";
      writePose(f, poses[i].corrected_pose);
      f << "\n";
    }
  }
}

SE3 LoopClosureModule::mapToOdom() const
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  return map_T_odom_;
}

std::vector<KeyframePose, Eigen::aligned_allocator<KeyframePose>> LoopClosureModule::keyframes() const
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  return estimates_;
}

std::vector<LoopInfo> LoopClosureModule::loops() const
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  return loops_;
}

PointCloudXYZRGB::Ptr LoopClosureModule::globalMap() const
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  return global_map_;
}

std::vector<TrajPose, Eigen::aligned_allocator<TrajPose>>
LoopClosureModule::trajectoryPoses()
{
  return correctFrames(snapshotFrames());
}

LoopClosureModule::FrameList LoopClosureModule::snapshotFrames()
{
  std::lock_guard<std::mutex> lock(frame_mtx_);
  return frames_;
}

std::vector<TrajPose, Eigen::aligned_allocator<TrajPose>>
LoopClosureModule::correctFrames(const FrameList& frames)
{
  const auto kfs = keyframes();
  std::vector<TrajPose, Eigen::aligned_allocator<TrajPose>> out;
  out.reserve(frames.size());
  size_t k = 0;   // first keyframe with t > frame t
  for (const auto& f : frames) {
    while (k < kfs.size() && kfs[k].t <= f.t) ++k;
    TrajPose p;
    p.timestamp = f.t;
    if (kfs.empty()) {
      p.corrected_pose = f.odom;
    } else if (k == 0) {
      p.corrected_pose = kfs[0].corrected * kfs[0].odom.inverse() * f.odom;
    } else if (k == kfs.size()) {
      p.corrected_pose = kfs[k - 1].corrected * kfs[k - 1].odom.inverse() * f.odom;
    } else {
      const KeyframePose& a = kfs[k - 1];
      const KeyframePose& b = kfs[k];
      const double r = (b.t > a.t) ? (f.t - a.t) / (b.t - a.t) : 0.0;
      p.corrected_pose = blend(a.corrected * a.odom.inverse() * f.odom, b.corrected * b.odom.inverse() * f.odom, r);
    }
    out.push_back(p);
  }
  return out;
}

} // namespace loop
} // namespace bev_scene
