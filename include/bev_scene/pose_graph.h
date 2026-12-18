// Pose graph of keyframe poses (world <- body), solved with Ceres (>= 2.1,
// Manifold API). Edges are relative poses Z_ij = X_i^-1 X_j with a square-root
// information matrix over the residual [translation; rotation (2 vec(dq))].
// Node 0 is held fixed (the gauge of the odometry frame).
#ifndef BEV_SCENE_LOOP_POSE_GRAPH_H
#define BEV_SCENE_LOOP_POSE_GRAPH_H

#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "bev_scene/types.h"

namespace bev_scene {
namespace loop {

struct PoseGraphEdge {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  int i = -1, j = -1;
  SE3 z_ij;                                                   // measured X_i^-1 X_j
  Eigen::Matrix<double, 6, 6> sqrt_info = Eigen::Matrix<double, 6, 6>::Identity();
  bool is_loop = false;
};

class PoseGraph {
public:
  // Nodes are numbered 0, 1, 2, ... in the order they are added.
  int addNode(const SE3& initial);
  void addEdge(const PoseGraphEdge& edge);
  void removeLastEdge() { if (!edges_.empty()) edges_.pop_back(); }

  // Squared whitened residual of an edge at the current node poses.
  double chi2(const PoseGraphEdge& edge) const;

  // Optimises all nodes (node 0 fixed). Huber losses (whitened units, 0: none):
  // `loop_huber_delta` on loop edges, `odom_huber_delta` on odometry edges (an
  // odometry jump far beyond its sigma then yields to the loops instead of
  // being kept). Returns false if Ceres fails.
  bool optimize(int max_iterations, double loop_huber_delta, double odom_huber_delta,
                std::string* report = nullptr);

  SE3 node(int id) const;
  void setNode(int id, const SE3& pose);
  int size() const { return static_cast<int>(nodes_.size()); }
  const std::vector<PoseGraphEdge, Eigen::aligned_allocator<PoseGraphEdge>>& edges() const { return edges_; }

  // Diagonal square-root information of a pose with the given standard deviations.
  static Eigen::Matrix<double, 6, 6> sqrtInfo(double sigma_t, double sigma_r_rad);

private:
  struct Node {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double q[4];   // x, y, z, w (Eigen order, EigenQuaternionManifold)
    double t[3];
  };
  std::vector<Node, Eigen::aligned_allocator<Node>> nodes_;
  std::vector<PoseGraphEdge, Eigen::aligned_allocator<PoseGraphEdge>> edges_;
};

}  // namespace loop
}  // namespace bev_scene

#endif  // BEV_SCENE_LOOP_POSE_GRAPH_H
