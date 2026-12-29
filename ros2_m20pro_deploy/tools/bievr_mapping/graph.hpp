#pragma once
#include "icp.hpp"
#include <Eigen/SparseCholesky>
namespace m20 {
struct Edge {
  int i, j;
  Pose relative;
  bool loop;
};
inline D6 error(const Edge& e, const Pose& a, const Pose& b) {
  Pose pred = a.inverse() * b;
  Eigen::AngleAxisd aa(e.relative.linear().transpose() * pred.linear());
  D6 g;
  g << pred.translation() - e.relative.translation(), aa.angle() * aa.axis();
  g.head<3>() /= e.loop ? .040 : .014;
  g.tail<3>() /= e.loop ? .012 : .003;
  return g;
}
inline Pose perturb(const Pose& p, const D6& dx) {
  Pose v = p;
  v.translation() += dx.head<3>();
  v.linear() = expR(dx.tail<3>()) * p.linear();
  return v;
}
// Sparse Gauss-Newton with the first pose fixed and Huber-weighted loop constraints.
inline std::vector<Pose> optimize(std::vector<Pose> poses, const std::vector<Edge>& edges,
                                  bool gravity = true) {
  using Sparse = Eigen::SparseMatrix<double>;
  int dim = 6 * (poses.size() - 1);
  for (int it = 0; it < 18; ++it) {
    std::vector<Eigen::Triplet<double>> terms;
    Eigen::VectorXd rhs = Eigen::VectorXd::Zero(dim);
    // A world-Z correction preserves the attitude estimated from the IMU.
    // Remove world roll and pitch columns, fixing the unused increments at zero.
    if (gravity) {
      for (int k = 0; k < dim; k += 6) {
        terms.emplace_back(k + 3, k + 3, 1.);
        terms.emplace_back(k + 4, k + 4, 1.);
      }
    }
    for (auto& e : edges) {
      auto& a = poses[e.i];
      auto& b = poses[e.j];
      D6 f = error(e, a, b);
      double w = e.loop ? 3. / std::max(3., f.norm()) : 1.;
      M6 ja, jb;
      for (int k = 0; k < 6; ++k) {
        if (gravity && (k == 3 || k == 4)) {
          ja.col(k).setZero();
          jb.col(k).setZero();
          continue;
        }
        D6 step = D6::Unit(k) * 1e-6;
        ja.col(k) = (error(e, perturb(a, step), b) - f) * 1e6;
        jb.col(k) = (error(e, a, perturb(b, step)) - f) * 1e6;
      }
      int l = 6 * (e.i - 1), r = 6 * (e.j - 1);
      auto block = [&](int x, int y, const M6& m) {
        if (x < 0 || y < 0) return;
        for (int i = 0; i < 6; i++)
          for (int j = 0; j < 6; j++) terms.emplace_back(x + i, y + j, w * m(i, j));
      };
      block(l, l, ja.transpose() * ja);
      block(l, r, ja.transpose() * jb);
      block(r, l, jb.transpose() * ja);
      block(r, r, jb.transpose() * jb);
      if (l >= 0) rhs.segment<6>(l) -= w * ja.transpose() * f;
      rhs.segment<6>(r) -= w * jb.transpose() * f;
    }
    Sparse h(dim, dim);
    h.setFromTriplets(terms.begin(), terms.end());
    Eigen::SimplicialLDLT<Sparse> solve(h);
    if (solve.info() != Eigen::Success) throw std::runtime_error("singular pose graph");
    Eigen::VectorXd dx = solve.solve(rhs);
    if (!dx.allFinite()) throw std::runtime_error("graph diverged");
    for (size_t i = 1; i < poses.size(); i++)
      poses[i] = perturb(poses[i], dx.segment<6>(6 * (i - 1)));
    if (dx.lpNorm<Eigen::Infinity>() < 1e-6) break;
  }
  return poses;
}
}  // namespace m20
