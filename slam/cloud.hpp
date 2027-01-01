#pragma once
#include <Eigen/Geometry>
#include <fstream>
#include <unordered_map>
#include <vector>
#include <cmath>
#include <stdexcept>
#include <cstdint>
namespace m20 {
struct Pt {
  float x, y, z, i;
};
static_assert(sizeof(Pt) == 16);
using Cloud = std::vector<Pt>;
using Vec = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;
// Range in the merged M20 body frame. A deskewed return may cross the
// boundary during the scan, so check acquisition and frame-end positions.
constexpr double max_output_range_m = 10.;
inline bool inOutputRange(double acquired2, const Vec& registered, const Vec& origin,
                          double radius2) {
  return acquired2 <= radius2 && (registered-origin).squaredNorm() <= radius2;
}
inline Vec xyz(const Pt& p) { return {p.x, p.y, p.z}; }
inline Pt point(const Vec& v, float i) { return {float(v.x()), float(v.y()), float(v.z()), i}; }
struct Cell {
  int x, y, z;
  bool operator==(const Cell&) const = default;
};
inline Cell cell(double x, double y, double z, double s) {
  return {int(std::floor(x * s)), int(std::floor(y * s)), int(std::floor(z * s))};
}
struct Hash {
  size_t operator()(const Cell& a) const {
    return uint32_t(a.x) * 73856093u ^ uint32_t(a.y) * 19349663u ^ uint32_t(a.z) * 83492791u;
  }
};
struct Centroid {
  double x = 0, y = 0, z = 0, i = 0;
  int n = 0;
  void add(const Pt& p) {
    x += p.x;
    y += p.y;
    z += p.z;
    i += p.i;
    ++n;
  }
  Pt get() const { return {float(x / n), float(y / n), float(z / n), float(i / n)}; }
};
struct Voxels {
  double inv;
  std::unordered_map<Cell, Centroid, Hash> m;
  explicit Voxels(double size) : inv(1. / size) {}
  void add(const Pt& p) { m[cell(p.x, p.y, p.z, inv)].add(p); }
  Cloud cloud() const {
    Cloud c;
    c.reserve(m.size());
    for (const auto& kv : m) c.push_back(kv.second.get());
    return c;
  }
};
inline std::ofstream output(const std::string& name) {
  std::ofstream f;
  f.exceptions(std::ios::failbit | std::ios::badbit);
  f.open(name, std::ios::binary);
  return f;
}
inline void write_pcd(const std::string& name, const Voxels& vox) {
  if (vox.m.empty()) throw std::runtime_error("empty output cloud");
  auto out = output(name);
  out << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 "
         "1 1\nWIDTH "
      << vox.m.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << vox.m.size()
      << "\nDATA binary\n";
  for (const auto& kv : vox.m) {
    Pt p = kv.second.get();
    out.write((char*)&p, sizeof p);
  }
  out.close();
}
}  // namespace m20
