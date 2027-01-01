#include "graph.hpp"
#include "map_refine.hpp"
#include <filesystem>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <tuple>
using namespace m20;
namespace fs = std::filesystem;
Pose getPose(std::istream& s) {
  double x, y, z, a, b, c, d;
  s >> x >> y >> z >> a >> b >> c >> d;
  if (!s) throw std::runtime_error("bad pose");
  Pose p = Pose::Identity();
  p.translation() = Vec(x, y, z);
  p.linear() = Eigen::Quaterniond(d, a, b, c).normalized().toRotationMatrix();
  return p;
}
std::vector<Key> readKeys(fs::path dir) {
  std::vector<Key> keys;
  std::ifstream txt(dir / "poses.csv"), bin(dir / "keyframes.bin", std::ios::binary);
  std::string line;
  std::getline(txt, line);
  while (std::getline(txt, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream in(line);
    Key k;
    int id;
    in >> k.ns;
    k.odom = getPose(in);
    in >> id >> k.match;
    k.ref = getPose(in);
    if (id < 0) continue;
    uint32_t count = 0;
    bin.read((char*)&count, sizeof count);
    if (count == 0 || count > 2000000 || id != int(keys.size()))
      throw std::runtime_error("bad keyframe index");
    k.pts.resize(count);
    bin.read((char*)k.pts.data(), sizeof(Pt) * count);
    if (!bin) throw std::runtime_error("truncated keyframe");
    k.length = keys.empty() ? 0
                            : keys.back().length +
                                  (k.odom.translation() - keys.back().odom.translation()).norm();
    keys.push_back(std::move(k));
  }
  if (keys.size() < 3 || bin.peek() != std::char_traits<char>::eof())
    throw std::runtime_error("incomplete keyframes");
  return keys;
}
Cloud neighborhood(const std::vector<Key>& keys, int id, const Vec& center) {
  Voxels vox(.105);
  for (int k = std::max(0, id - 4); k <= std::min(int(keys.size()) - 1, id + 4); ++k) {
    if (std::abs(keys[k].length - keys[id].length) > 1.2) continue;
    for (auto& p : keys[k].pts) {
      Vec d = xyz(p) - center;
      if (d.squaredNorm() < 144 && std::abs(d.z()) < 3.2) vox.add(point(d, p.i));
    }
  }
  return vox.cloud();
}
struct Pair {
  int i, j;
  double dist;
};
std::vector<Pair> propose(const std::vector<Key>& keys) {
  std::vector<Pair> cand, selected;
  for (int j = 1; j < int(keys.size()); ++j) {
    for (int i = 0; i < j; ++i) {
      if (keys[j].ns - keys[i].ns < 18000000000LL || keys[j].length - keys[i].length < 14.)
        continue;
      Vec d = keys[i].odom.translation() - keys[j].odom.translation();
      if (d.norm() < 2.5 && std::abs(d.z()) < 1.) cand.push_back({i, j, d.norm()});
    }
  }
  std::sort(cand.begin(), cand.end(),
            [](auto a, auto b) { return std::tie(a.dist, a.i, a.j) < std::tie(b.dist, b.i, b.j); });
  for (auto c : cand) {
    bool fresh = true;
    for (auto s : selected)
      if (std::abs(keys[s.j].length - keys[c.j].length) < 2.5 &&
          std::abs(keys[s.i].length - keys[c.i].length) < 4.) {
        fresh = false;
        break;
      }
    if (fresh) selected.push_back(c);
    if (selected.size() >= 80) break;
  }
  return selected;
}
void savePose(std::ostream& o, const Pose& p) {
  Eigen::Quaterniond q(p.linear());
  auto v = p.translation();
  o << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << q.x() << ',' << q.y() << ',' << q.z()
    << ',' << q.w();
}
int main(int argc, char** argv) try {
  const bool free_attitude = argc == 4 && std::string(argv[3]) == "--se3";
  const bool audit = argc == 4 && std::string(argv[3]) == "--audit";
  const bool refine = audit || (argc == 4 && std::string(argv[3]) == "--refine");
  const bool compare = argc == 5 && std::string(argv[3]) == "--compare-range";
  if (argc != 3 && !free_attitude && !compare && !refine)
    throw std::runtime_error("usage: mapper_graph KEYFRAME_DIR NEW_MAP_DIR [--se3 | --compare-range METRES | --refine | --audit]");
  double range = 0;
  if (compare) {
    size_t consumed = 0;
    range = std::stod(argv[4], &consumed);
    if (consumed != std::string(argv[4]).size() || !std::isfinite(range) || range <= 0)
      throw std::runtime_error("comparison range must be positive and finite");
  }
  auto keys = readKeys(argv[1]);
  fs::path dir = argv[2];
  if (!fs::create_directory(dir)) throw std::runtime_error("choose a fresh map directory");
  auto report = output(dir / "loops.csv");
  report << "i,j,distance,cover,rmse,weak_axis,translation,rotation,roundtrip,geometric_pass,used,"
            "post_m,post_rad\n";
  std::vector<Pose> odom;
  std::vector<Edge> edges;
  for (int i = 0; i < int(keys.size()); ++i) {
    odom.push_back(keys[i].odom);
    if (i) edges.push_back({i - 1, i, odom[i - 1].inverse() * odom[i], false});
  }
  auto candidates = propose(keys);
  std::vector<Fit> fits;
  std::vector<Edge> verified;
  for (auto [i, j, dist] : candidates) {
    Vec center = odom[j].translation();
    auto target = neighborhood(keys, i, center), source = neighborhood(keys, j, center);
    auto fit = reciprocal(target, source);
    fits.push_back(fit);
    // Local registration moves points from the current visit into the older submap.
    Pose corr = fit.change;
    corr.translation() += center - corr.linear() * center;
    verified.push_back({i, j, odom[i].inverse() * corr * odom[j], true});
  }
  auto adjusted = odom;
  std::vector<bool> used;
  for (auto& f : fits) used.push_back(f.valid);
  // Eliminate inconsistent loop edges, then solve from the original odometry again.
  // No detected revisit means byte-identical maps without resampling.
  for (size_t pass = 0; pass <= fits.size(); ++pass) {
    auto graph = edges;
    for (size_t k = 0; k < used.size(); k++)
      if (used[k]) graph.push_back(verified[k]);
    if (graph.size() == edges.size()) {
      adjusted = odom;
      break;
    }
    adjusted = optimize(odom, graph, !free_attitude);
    double worst = 1;
    int reject = -1;
    for (size_t k = 0; k < used.size(); k++)
      if (used[k]) {
        auto& e = verified[k];
        Pose res = e.relative.inverse() * adjusted[e.i].inverse() * adjusted[e.j];
        double ratio = std::max(res.translation().norm() / .12, angle(res) / .035);
        if (ratio > worst) {
          reject = k;
          worst = ratio;
        }
      }
    if (reject < 0) break;
    used[reject] = false;
  }
  int accepted = std::count(used.begin(), used.end(), true);
  for (size_t k = 0; k < fits.size(); ++k) {
    auto& e = verified[k];
    auto& f = fits[k];
    Pose post = e.relative.inverse() * adjusted[e.i].inverse() * adjusted[e.j];
    report << e.i << ',' << e.j << ',' << candidates[k].dist << ',' << f.coverage << ',' << f.rms
           << ',' << f.axis << ',' << f.travel << ',' << f.turn << ',' << f.reverse << ','
           << int(f.valid) << ',' << int(used[k]) << ',' << post.translation().norm() << ','
           << angle(post) << '\n';
  }
  report.close();
  // Apply a single change of world frame after all loop checks. A common
  // frame rotation is not per-key drift and must not count toward max_shift.
  const auto alignment = refine ? alignGravity(argv[1],keys,adjusted) : Alignment{};
  auto finalPoses=adjusted;
  if (alignment.applied) for (auto& p:finalPoses) p=alignment.transform*p;
  auto poses = output(dir / "keyposes.csv");
  poses << std::fixed << std::setprecision(9)
        << "id,ns,length,x,y,z,qx,qy,qz,qw,ox,oy,oz,oqx,oqy,oqz,oqw,has_ref,rx,ry,rz,rqx,rqy,rqz,"
           "rqw\n";
  double maxchange = 0;
  int shared = 0;
  for (int i = 0; i < int(keys.size()); i++) {
    auto& k = keys[i];
    double shift = (adjusted[i].translation() - odom[i].translation()).norm();
    maxchange = std::max(maxchange, shift);
    if (!adjusted[i].matrix().allFinite() || shift > 2.5 ||
        angle(odom[i].inverse() * adjusted[i]) > .25)
      throw std::runtime_error("large correction, inspect loops.csv");
    poses << i << ',' << k.ns << ',' << k.length;
    savePose(poses, odom[i]);
    savePose(poses, finalPoses[i]);
    poses << ',' << int(k.match);
    savePose(poses, k.ref);
    poses << '\n';
    if (k.match) ++shared;
  }
  poses.close();
  auto make = [&](const std::string& name, int mode, double radius = 0.) {
    Voxels map(.10);
    for (size_t i = 0; i < keys.size(); ++i) {
      auto& k = keys[i];
      if (mode == 2 && !k.match) continue;
      Pose change = (mode == 1 ? adjusted[i] : k.ref) * odom[i].inverse();
      for (auto& p : k.pts) {
        // Distance from the keyframe body pose, before final voxel averaging.
        // Comparison maps never affect LIO, loop matching or the full map.
        if (radius > 0. && (xyz(p)-odom[i].translation()).squaredNorm() > radius*radius)
          continue;
        if (mode == 0)
          map.add(p);
        else
          map.add(point(change * xyz(p), p.i));
      }
    }
    write_pcd((dir / name).string(), map);
    std::cerr << name << " " << map.m.size() << " voxels\n";
  };
  make("bievr.pcd", 0);
  auto stats = output(dir / "summary.txt");
  if (refine) {
    if (audit) make("raw_loop.pcd",1);
    CleanMap cleaned;
    cleaned.accumulate(keys,finalPoses);
    if (audit) write_pcd(dir/"aligned.pcd",cleaned.all);
    cleaned.filter(keys,finalPoses);
    if (audit) write_pcd(dir/"debody.pcd",cleaned.exportCloud(true));
    write_pcd(dir/"bievr_loop.pcd",cleaned.exportCloud());
    constexpr double degrees=180./3.141592653589793;
    stats << "gravity_samples " << alignment.samples << "\ngravity_blocks " << alignment.blocks
          << "\ngravity_applied " << int(alignment.applied)
          << "\ngravity_tilt_deg " << alignment.tilt*degrees
          << "\ngravity_spread_deg " << alignment.spread*degrees
          << "\nsource_voxels " << cleaned.all.m.size()
          << "\nshort_voxels " << cleaned.suspect << "\nnear_removed " << cleaned.body
          << "\nother_removed " << cleaned.transient << "\n";
  } else if (accepted)
    make("bievr_loop.pcd", 1);
  else
    fs::copy_file(dir / "bievr.pcd", dir / "bievr_loop.pcd");
  if (shared > 1) make("reference_odom.pcd", 2);
  if (compare) make("range_comparison.pcd", accepted ? 1 : 0, range);
  if (compare) stats << "comparison_range_m " << range << "\n";
  stats << "dof " << (free_attitude ? 6 : 4) << "\n";
  stats << "keys " << keys.size() << "\nref_keys " << shared << "\nlength_m " << keys.back().length
        << "\ncandidates " << fits.size() << "\nloops " << accepted << "\nmax_shift_m " << maxchange
        << "\n";
  stats.close();
  std::cerr << "path=" << keys.back().length << " candidates=" << fits.size()
            << " accepted=" << accepted << " max_change=" << maxchange << "\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << "graph failed: " << e.what() << '\n';
  return 1;
}
