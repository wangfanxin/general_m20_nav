#pragma once
#include "cloud.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
namespace m20 {
using D6 = Eigen::Matrix<double, 6, 1>;
using M6 = Eigen::Matrix<double, 6, 6>;
inline Eigen::Matrix3d expR(Vec v) {
  double a = v.norm();
  if (a < 1e-13) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(a, v / a).toRotationMatrix();
}
inline double angle(const Pose& T) { return Eigen::AngleAxisd(T.linear()).angle(); }
struct Plane {
  Vec center = Vec::Zero(), normal = Vec::Zero();
  Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
  int n = 0;
  void add(const Vec& p) {
    ++n;
    center += p;
    second.noalias() += p * p.transpose();
  }
  bool estimate() {
    if (n < 6) return false;
    center /= n;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> e(second / n - center * center.transpose());
    if (e.info() != Eigen::Success || e.eigenvalues()[1] < .00025 ||
        e.eigenvalues()[0] > .18 * e.eigenvalues()[1])
      return false;
    normal = e.eigenvectors().col(0);
    return true;
  }
};
class Surface {
  double inv;
  std::unordered_map<Cell, Plane, Hash> grid;

 public:
  Surface(const Cloud& pts, double step) : inv(1. / step) {
    for (auto& p : pts) grid[cell(p.x, p.y, p.z, inv)].add(xyz(p));
    for (auto it = grid.begin(); it != grid.end();) {
      if (!it->second.estimate())
        it = grid.erase(it);
      else
        ++it;
    }
  }
  const Plane* nearest(const Vec& p) const {
    Cell k = cell(p.x(), p.y(), p.z(), inv);
    double best = 1.65 / (inv * inv);
    const Plane* b = nullptr;
    for (int i = -1; i <= 1; ++i)
      for (int j = -1; j <= 1; ++j)
        for (int l = -1; l <= 1; ++l) {
          auto it = grid.find({k.x + i, k.y + j, k.z + l});
          if (it == grid.end()) continue;
          double d = (p - it->second.center).squaredNorm();
          if (d < best) {
            b = &it->second;
            best = d;
          }
        }
    return b;
  }
};
struct Fit {
  Pose change = Pose::Identity();
  double coverage = 0, rms = 999, axis = 0, travel = 0, turn = 0, reverse = 0;
  bool valid = false;
};
inline Cloud stride_sample(const Cloud& c, size_t maxPts) {
  Cloud z;
  const size_t step = std::max<size_t>(1, (c.size() + maxPts - 1) / maxPts);
  for (size_t k = 0; k < c.size(); k += step) z.push_back(c[k]);
  return z;
}
// All coordinates here are relative to the candidate pose, in the odometry axes.
// Reject poorly constrained corridors where point-to-plane geometry is singular.
inline Fit align(const Cloud& target, const Cloud& moving) {
  Fit f;
  if (target.size() < 500 || moving.size() < 500) return f;
  auto set = stride_sample(moving, 4200);
  for (double scale : {.6, .30}) {
    Surface grid(target, scale);
    for (int it = 0; it <= 14; ++it) {
      M6 h = M6::Zero();
      D6 b = D6::Zero();
      int n = 0;
      double ss = 0.;
      const bool evaluate = it == 14;
      double cap = evaluate ? .095 : scale * .64, delta = evaluate ? .06 : scale * .16;
      for (const auto& p : set) {
        Vec u = f.change * xyz(p);
        auto a = grid.nearest(u);
        if (!a) continue;
        double r = a->normal.dot(u - a->center);
        if (std::abs(r) > cap) continue;
        double w = delta / std::max(delta, std::abs(r));
        D6 j;
        j << a->normal, u.cross(a->normal);
        b.noalias() += j * (w * r);
        h.noalias() += w * j * j.transpose();
        ss += r * r;
        ++n;
      }
      if (n < 180) return f;
      if (evaluate) {
        f.coverage = double(n) / set.size();
        f.rms = std::sqrt(ss / n);
        auto ev = h.topLeftCorner<3, 3>().eval().selfadjointView<Eigen::Lower>().eigenvalues();
        f.axis = ev[0] / n;
        break;
      }
      D6 dx = -h.ldlt().solve(b);
      if (!dx.allFinite() || dx.head<3>().norm() > .65 || dx.tail<3>().norm() > .18) return f;
      Pose step = Pose::Identity();
      step.translation() = dx.head<3>();
      step.linear() = expR(dx.tail<3>());
      f.change = step * f.change;
      if (dx.norm() < .0001) it = 13;
    }
  }
  f.travel = f.change.translation().norm();
  f.turn = angle(f.change);
  f.valid = f.coverage > .38 && f.rms < .05 && f.axis > .024 && f.travel < 1.25 && f.turn < .16;
  return f;
}
inline Fit reciprocal(const Cloud& a, const Cloud& b) {
  auto ab = align(a, b);
  if (!ab.valid) return ab;
  auto ba = align(b, a);
  auto cycle = ab.change * ba.change;
  ab.reverse = cycle.translation().norm() + 4 * angle(cycle);
  ab.valid = ba.valid && ab.reverse < .12;
  return ab;
}
}  // namespace m20