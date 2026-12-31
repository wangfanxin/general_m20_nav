#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

namespace scan_planner
{
// Resample a nonempty moving tail for the cubic spline initializer. A hold,
// one remaining sample or a repeated endpoint cannot seed a splice.
inline bool sampleReplanTail(const std::vector<Eigen::Vector3d>& tail,
                             const Eigen::Vector3d& goal, double spacing,
                             std::vector<Eigen::Vector3d>& points)
{
  points.clear();
  if (tail.size() < 2 || !goal.allFinite() || !(spacing > 0.)) return false;
  std::vector<double> arc(tail.size(), 0.);
  for (size_t i = 1; i < tail.size(); ++i)
    arc[i] = arc[i-1] + (tail[i] - tail[i-1]).norm();
  if (!std::isfinite(arc.back()) || arc.back() < 1e-5) return false;
  // Keep the nominal spacing whenever possible. Six samples plus the
  // local goal meet the initializer's minimum without an unbounded retry.
  spacing = std::min(spacing, arc.back() / 6.);
  if (arc.back() / spacing > 1024.) return false;
  size_t i = 0;
  for (double s = 0.; s < arc.back(); s += spacing)
  {
    while (i+1 < arc.size() && s >= arc[i+1]) ++i;
    if (i+1 == arc.size()) return false;
    const double u = (s - arc[i]) / (arc[i+1] - arc[i]);
    points.push_back(tail[i] + u * (tail[i+1] - tail[i]));
  }
  points.push_back(goal);
  return points.size() >= 7;
}

// Rank both shoulders of an obstructed straight section. Estimate the
// narrowest extra clearance along each exit using the inflated map. Favor
// staying on the current side if the extra space is comparable. The full
// entry, exit and splice are still checked by the spline validator.
template<class Occupied>
double chooseBypass(double first, double exit, double current, double limit, Occupied occupied)
{
  double best = 0., best_score = -1.e9;
  for (double offset : {.48, -.48, .68, -.68, .78, -.78})
  {
    if (limit > 0. && std::abs(offset) > limit) continue;
    bool clear = true;
    int margin = 5;
    const int n = std::max(1, static_cast<int>(std::ceil((exit - first) / .04)));
    for (int i = 0; i <= n; ++i)
    {
      const double d = first + (exit - first) * i / n;
      if (occupied(d, offset)) { clear = false; break; }
      for (int j = 1; j <= margin; ++j)
        if (occupied(d, offset + j*.05) || occupied(d, offset - j*.05))
        {
          margin = j-1;
          break;
        }
    }
    if (!clear) continue;
    const double score = .05 * margin - .15 * std::abs(offset-current);
    if (score > best_score) { best = offset; best_score = score; }
  }
  return best;
}
}  // namespace scan_planner
