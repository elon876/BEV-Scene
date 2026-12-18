#include "bev_scene/pose_graph.h"

#include <ceres/ceres.h>

namespace bev_scene {
namespace loop {

namespace {

// Residual of a relative-pose edge (ceres-solver examples/slam/pose_graph_3d):
//   r = sqrt_info * [ R_i^T (t_j - t_i) - t_ij ;  2 vec(q_ij * (q_i^-1 q_j)^-1) ]
struct RelativePoseError {
  RelativePoseError(const SE3& z, const Eigen::Matrix<double, 6, 6>& sqrt_info)
      : q_ij(z.unit_quaternion()), t_ij(z.translation()), sqrt_info(sqrt_info) {}

  template <typename T>
  bool operator()(const T* const qi_, const T* const ti_, const T* const qj_, const T* const tj_,
                  T* residual_) const
  {
    Eigen::Map<const Eigen::Quaternion<T>> qi(qi_), qj(qj_);
    Eigen::Map<const Eigen::Matrix<T, 3, 1>> ti(ti_), tj(tj_);
    const Eigen::Quaternion<T> qi_inv = qi.conjugate();
    const Eigen::Quaternion<T> q_est = qi_inv * qj;
    const Eigen::Matrix<T, 3, 1> t_est = qi_inv * (tj - ti);
    const Eigen::Quaternion<T> dq = q_ij.template cast<T>() * q_est.conjugate();

    Eigen::Map<Eigen::Matrix<T, 6, 1>> r(residual_);
    r.template head<3>() = t_est - t_ij.template cast<T>();
    r.template tail<3>() = T(2.0) * dq.vec();
    r.applyOnTheLeft(sqrt_info.template cast<T>());
    return true;
  }

  static ceres::CostFunction* create(const SE3& z, const Eigen::Matrix<double, 6, 6>& sqrt_info)
  {
    return new ceres::AutoDiffCostFunction<RelativePoseError, 6, 4, 3, 4, 3>(new RelativePoseError(z, sqrt_info));
  }

  const Eigen::Quaterniond q_ij;
  const Eigen::Vector3d t_ij;
  const Eigen::Matrix<double, 6, 6> sqrt_info;
};

}  // namespace

int PoseGraph::addNode(const SE3& initial)
{
  nodes_.emplace_back();
  const int id = static_cast<int>(nodes_.size()) - 1;
  setNode(id, initial);
  return id;
}

void PoseGraph::addEdge(const PoseGraphEdge& edge) { edges_.push_back(edge); }

SE3 PoseGraph::node(int id) const
{
  const Node& n = nodes_.at(id);
  return SE3(Eigen::Quaterniond(n.q[3], n.q[0], n.q[1], n.q[2]).normalized(), Eigen::Vector3d(n.t[0], n.t[1], n.t[2]));
}

void PoseGraph::setNode(int id, const SE3& pose)
{
  if (id < 0 || id >= size()) return;
  Node& n = nodes_[id];
  const Eigen::Quaterniond q = pose.unit_quaternion();
  n.q[0] = q.x(); n.q[1] = q.y(); n.q[2] = q.z(); n.q[3] = q.w();
  n.t[0] = pose.translation().x(); n.t[1] = pose.translation().y(); n.t[2] = pose.translation().z();
}

double PoseGraph::chi2(const PoseGraphEdge& e) const
{
  const RelativePoseError f(e.z_ij, e.sqrt_info);
  double r[6];
  f(nodes_.at(e.i).q, nodes_.at(e.i).t, nodes_.at(e.j).q, nodes_.at(e.j).t, r);
  double s = 0;
  for (double v : r) s += v * v;
  return s;
}

Eigen::Matrix<double, 6, 6> PoseGraph::sqrtInfo(double sigma_t, double sigma_r_rad)
{
  Eigen::Matrix<double, 6, 6> s = Eigen::Matrix<double, 6, 6>::Zero();
  s.diagonal() << 1.0 / sigma_t, 1.0 / sigma_t, 1.0 / sigma_t, 1.0 / sigma_r_rad, 1.0 / sigma_r_rad, 1.0 / sigma_r_rad;
  return s;
}

bool PoseGraph::optimize(int max_iterations, double loop_huber_delta, double odom_huber_delta, std::string* report)
{
  if (nodes_.size() < 2 || edges_.empty()) return true;

  ceres::Problem problem;
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
  auto* quaternion_manifold = new ceres::EigenQuaternionManifold;
#else
  auto* quaternion_manifold = new ceres::EigenQuaternionParameterization;
#endif
  for (auto& n : nodes_) {
    problem.AddParameterBlock(n.q, 4, quaternion_manifold);
    problem.AddParameterBlock(n.t, 3);
  }
  for (const auto& e : edges_) {
    const double delta = e.is_loop ? loop_huber_delta : odom_huber_delta;
    ceres::LossFunction* loss = delta > 0 ? new ceres::HuberLoss(delta) : nullptr;
    problem.AddResidualBlock(RelativePoseError::create(e.z_ij, e.sqrt_info), loss, nodes_[e.i].q, nodes_[e.i].t,
                             nodes_[e.j].q, nodes_[e.j].t);
  }
  problem.SetParameterBlockConstant(nodes_[0].q);
  problem.SetParameterBlockConstant(nodes_[0].t);

  ceres::Solver::Options options;
  options.max_num_iterations = max_iterations;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  if (ceres::IsSparseLinearAlgebraLibraryTypeAvailable(ceres::SUITE_SPARSE))
    options.sparse_linear_algebra_library_type = ceres::SUITE_SPARSE;
  else if (ceres::IsSparseLinearAlgebraLibraryTypeAvailable(ceres::EIGEN_SPARSE))
    options.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
  else
    options.linear_solver_type = ceres::DENSE_QR;
  options.num_threads = 1;   // small graphs; no competition with the odometry's OpenMP threads
  options.minimizer_progress_to_stdout = false;

  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (report) *report = summary.BriefReport();
  return summary.IsSolutionUsable();
}

}  // namespace loop
}  // namespace bev_scene
