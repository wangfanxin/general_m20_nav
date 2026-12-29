#pragma once
// Compact append-only snapshots in the BIEVR world frame. Nothing here waits for a client.
#include "cloud.hpp"
#include <filesystem>
#include <chrono>
#include <limits>
#include <cstdio>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/serialization.hpp>
#include <unordered_set>
namespace m20 {
struct PipeFrame {
  uint32_t header = 0;
  bool next() {
    size_t n = std::fread(&header, 1, sizeof(header), stdin);
    if (!n && std::feof(stdin)) return false;
    if (n != sizeof(header) || !(header & 0x7fffffff) || (header & 0x7fffffff) > 16000000)
      throw std::runtime_error("invalid CDR pipe header");
    return true;
  }
  bool isImu() const { return header >> 31; }
  template <class T> T read() {
    static rclcpp::Serialization<T> ser;
    size_t len = header & 0x7fffffff;
    rclcpp::SerializedMessage msg(len);
    auto& s = msg.get_rcl_serialized_message();
    if (std::fread(s.buffer, 1, len, stdin) != len) throw std::runtime_error("truncated CDR pipe");
    s.buffer_length = len;
    T out;
    ser.deserialize_message(&msg, &out);
    return out;
  }
};
class Preview {
  struct Voxel { int16_t x,y,z; uint16_t seq; };
  static_assert(sizeof(Voxel) == 8);
  using Path = std::filesystem::path;
  Path root;
  std::ofstream cloud, trail;
  std::unordered_map<Cell, unsigned, Hash> seen;
  std::vector<Vec> history;
  std::vector<double> distance;
  double meters = 0, maxStep = 0;
  unsigned count = 0;
  int overlap = -1, fast = 0;
  bool clipped = false;
 public:
  explicit Preview(Path dir) : root(dir), cloud(output(dir / "cloud.bin")),
                              trail(output(dir / "trail.bin")) {}
  void pose(const Pose& T) {
    Vec pos = T.translation();
    if (!history.empty()) {
      double step = (pos-history.back()).norm();
      if (step > .005) meters += step;
      maxStep = std::max(step,maxStep);
      if (step > .35) ++fast;
    }
    history.push_back(pos);
    distance.push_back(meters);
    float row[] = {float(pos.x()),float(pos.y()),float(pos.z()),
                   float(std::atan2(T(1,0),T(0,0)))};
    trail.write((char*)row,sizeof(row));
  }
  void update(const Cloud& points, int packets, int windows, int gaps, int single, int imuGaps) {
    unsigned seq = history.size();
    Vec here = history.back();
    bool revisit = false;
    for (unsigned i = 0; i+250 < seq; i+=10) {
      if (meters-distance[i]>8 && (history[i]-here).squaredNorm() < 2.25) {
        revisit = true;
        break;
      }
    }
    std::unordered_set<Cell,Hash> scan;
    std::vector<Voxel> fresh, recent;
    int matched = 0, total = 0;
    for (const auto& p : points) {
      if (std::max({std::abs(p.x),std::abs(p.y),std::abs(p.z)}) > 3000.) continue;
      Cell c = cell(p.x,p.y,p.z,8.);
      if (!scan.insert(c).second) continue;
      Voxel v{int16_t(c.x),int16_t(c.y),int16_t(c.z),uint16_t(std::min(seq,65535u))};
      if (seen.size()<3000000) {
        if (seen.emplace(c,seq).second) fresh.push_back(v);
      } else clipped = true;
      if ((xyz(p)-here).squaredNorm()>100) continue;
      if (recent.size()<4500) recent.push_back(v);
      // Local wall support on a revisit, not an absolute position-error measurement.
      if (!revisit || p.z < here.z()-.15 || p.z > here.z()+1.4 || total>=1200) continue;
      ++total;
      bool ok = false;
      for (int a=-1;a<=1&&!ok;a++) for (int b=-1;b<=1&&!ok;b++) for (int d=-1;d<=1;d++) {
        auto old = seen.find(Cell{c.x+a,c.y+b,c.z+d});
        if (old!=seen.end() && old->second+250 < seq) { ok = true; break; }
      }
      matched += ok;
    }
    overlap = total>=150 ? std::lround(100.*matched/total) : -1;
    if (!fresh.empty()) cloud.write((char*)fresh.data(),fresh.size()*sizeof(Voxel));
    count += fresh.size();
    cloud.flush();
    trail.flush();
    auto now = output(root/"recent.tmp");
    if (!recent.empty()) now.write((char*)recent.data(),recent.size()*sizeof(Voxel));
    now.close();
    std::filesystem::rename(root/"recent.tmp",root/"recent.bin");
    auto s = output(root/"preview.tmp");
    s << "{\"voxels\":" << count << ",\"poses\":" << seq << ",\"meters\":" << meters
      << ",\"packets\":" << packets << ",\"windows\":" << windows << ",\"gaps\":" << gaps
      << ",\"single\":" << single << ",\"imu_gaps\":" << imuGaps
      << ",\"max_step\":" << maxStep << ",\"jumps\":" << fast << ",\"overlap\":" << overlap
      << ",\"clipped\":" << int(clipped) << "}\n";
    s.close();
    std::filesystem::rename(root/"preview.tmp",root/"preview.json");
  }
};
} // namespace m20
