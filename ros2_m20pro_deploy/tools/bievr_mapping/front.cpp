// Online pipe or offline SQLite. No DDS publishers or actuator access.
#include "preview.hpp"
#include "gravity.hpp"
#include <map>
#include <filesystem>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <bievr_ros_common/conversions.h>
#include <bievr_lio/config_loader.h>
#include <bievr_lio/synchronizer.h>
#include <tbb/global_control.h>
#include <tbb/task_scheduler_observer.h>
#include <tbb/task_arena.h>
#include <sqlite3.h>
#include <sys/resource.h>
#include <sched.h>
#include <chrono>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <atomic>
using Clk = std::chrono::steady_clock;
using namespace bievr;
struct Affinity : tbb::task_scheduler_observer {
  int n;
  std::atomic<unsigned> mask{0};
  Affinity(int nt) : n(nt) { observe(true); }
  void on_scheduler_entry(bool) override {
    cpu_set_t s;
    CPU_ZERO(&s);
    int i = tbb::this_task_arena::current_thread_index();
    int cpu = 4 + std::max(0, i) % n;
    CPU_SET(cpu, &s);
    if (!sched_setaffinity(0, sizeof(s), &s)) mask |= 1u << cpu;
  }
  ~Affinity() { observe(false); }
};
template <class T>
T decode(sqlite3_stmt* q) {
  static rclcpp::Serialization<T> ser;
  auto n = sqlite3_column_bytes(q, 0);
  rclcpp::SerializedMessage msg(n);
  auto& s = msg.get_rcl_serialized_message();
  memcpy(s.buffer, sqlite3_column_blob(q, 0), n);
  s.buffer_length = n;
  T out;
  ser.deserialize_message(&msg, &out);
  return out;
}

using namespace m20;
namespace fs = std::filesystem;
constexpr int64_t period = 100000000;
static void check(bool good, const char* msg) {
  if (!good) throw std::runtime_error(msg);
}
struct PoseAt {
  int64_t ns;
  Pose T;
};
static Pose interpolate(const PoseAt& a, const PoseAt& b, int64_t ns) {
  double x = double(ns - a.ns) / (b.ns - a.ns);
  Pose T = Pose::Identity();
  T.linear() = Eigen::Quaterniond(a.T.linear())
                   .slerp(x, Eigen::Quaterniond(b.T.linear()))
                   .toRotationMatrix();
  T.translation() = a.T.translation() * (1 - x) + b.T.translation() * x;
  return T;
}
static void dumpPose(std::ostream& o, const Pose& T) {
  const auto& v = T.translation();
  Eigen::Quaterniond q(T.linear());
  o << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << q.x() << ',' << q.y() << ',' << q.z()
    << ',' << q.w();
}
struct Sample {
  double x, y, z, dt, i;
  bool upper;
};
struct Window {
  std::vector<Sample> points;
  size_t low = 0, high = 0;
  int64_t last = 0;
};
int main(int argc, char** argv) try {
  check(argc == 5, "usage: mapper_front DB3_OR_STDIN_DASH NEW_OUTPUT_DIR STRIDE THREADS");
  int stride = std::stoi(argv[3]), nt = std::stoi(argv[4]);
  check(stride >= 1 && stride <= 8 && nt >= 1 && nt <= 4, "bad stride/threads");
  tbb::global_control ctl(tbb::global_control::max_allowed_parallelism, nt);
  Affinity aff(nt);
  fs::path dir = argv[2];
  check(fs::create_directory(dir), "choose a fresh output directory");
  const bool live = std::string(argv[1]) == "-";
  std::unique_ptr<Preview> preview;
  if (live) preview = std::make_unique<Preview>(dir);
  PipeFrame inputFrame;
  sqlite3* db = nullptr;
  if (!live) check(sqlite3_open_v2(argv[1], &db, SQLITE_OPEN_READONLY, nullptr) == SQLITE_OK,
        "read-only db3 open failed");
  auto query = [&](const char* topic) {
    sqlite3_stmt* q = nullptr;
    check(sqlite3_prepare_v2(db,
                             "SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics "
                             "WHERE name=?1) ORDER BY timestamp,id",
                             -1, &q, nullptr) == SQLITE_OK,
          sqlite3_errmsg(db));
    sqlite3_bind_text(q, 1, topic, -1, SQLITE_TRANSIENT);
    return q;
  };
  auto next = [&](sqlite3_stmt* q) {
    int rc = sqlite3_step(q);
    check(rc == SQLITE_ROW || rc == SQLITE_DONE, sqlite3_errmsg(db));
    return rc == SQLITE_ROW;
  };
  sqlite3_stmt* q = nullptr;
  std::vector<ImuMeasurement> imus;
  std::vector<Eigen::Quaterniond> attitudes;
  const auto settings = YAML::LoadFile("mapper/m20.yaml");
  const auto gravity = settings["gravity"];
  const double offset_ms = settings["lidar_to_imu_ms"].as<double>(0.);
  check(std::isfinite(offset_ms) && std::abs(offset_ms) <= 100., "invalid lidar_to_imu_ms");
  const int64_t offset_ns = std::llround(offset_ms * 1e6);
  auto tilt = [&](const char* field, double x) {
    const auto v = settings[field].as<std::vector<double>>();
    check(v.size() == 2, "head tilt must be [roll, pitch] in degrees");
    return HeadTilt(x, v[0], v[1]);
  };
  const auto front = tilt("front_tilt_deg", .32028);
  const auto rear = tilt("rear_tilt_deg", -.32028);
  const double tilt_weight = gravity["tilt_weight"].as<double>();
  const double still_s = gravity["stationary_s"].as<double>();
  check(std::isfinite(still_s) && still_s >= 1.8 && still_s <= 10. &&
        std::isfinite(tilt_weight) && tilt_weight >= 0., "invalid gravity settings");
  const uint64_t still_ns = std::llround(still_s * 1e9);
  int imu_gap = 0, duplicates = 0;
  auto ingest = [&](const sensor_msgs::msg::Imu& m) {
    ImuMeasurement im;
    msgToImuMeasurement(m, im);
    check(im.acc.allFinite() && im.gyro.allFinite(), "nonfinite imu");
    if (!imus.empty()) {
      check(im.stamp >= imus.back().stamp, "IMU clock reversed; split recording first");
      if (im.stamp == imus.back().stamp) {
        ++duplicates;
        return;
      }
      if (im.stamp - imus.back().stamp > 25000000) ++imu_gap;
    }
    if (tilt_weight > 0.) {
      const auto& q = m.orientation;
      Eigen::Quaterniond a(q.w, q.x, q.y, q.z);
      check(m.orientation_covariance[0] >= 0. && a.coeffs().allFinite() &&
            std::abs(a.norm()-1.) < .02, "missing or invalid fused IMU orientation");
      attitudes.push_back(a.normalized());
    }
    imus.push_back(im);
  };
  if (!live) {
    q = query("/m20/imu");
    while (next(q)) ingest(decode<sensor_msgs::msg::Imu>(q));
    sqlite3_finalize(q);
    check(imus.size() > 100, "missing /m20/imu");
  }
  // The historical odometry is used only to reproject identical keyframes for comparison.
  std::vector<PoseAt> reference;
  if (!live) q = query("/lio/odom");
  while (!live && next(q)) {
    auto o = decode<nav_msgs::msg::Odometry>(q);
    auto& a = o.pose.pose.position;
    auto& b = o.pose.pose.orientation;
    int64_t t = conv_detail::stampToNs(o.header.stamp);
    Eigen::Quaterniond r(b.w, b.x, b.y, b.z);
    if ((!reference.empty() && t <= reference.back().ns) || std::abs(r.norm() - 1) > .01) continue;
    Pose P = Pose::Identity();
    P.linear() = r.normalized().toRotationMatrix();
    P.translation() = Vec(a.x, a.y, a.z);
    if (P.matrix().allFinite()) reference.push_back({t, P});
  }
  if (!live) sqlite3_finalize(q);
  Config cfg;
  check(loadConfigFromYaml({"BIEVR-LIO/config/params.yaml", "mapper/m20.yaml"}, cfg), "config");
  auto& c = cfg.pipeline_config;
  const double radius = settings["map_output_range_m"].as<double>(max_output_range_m);
  check(std::isfinite(radius) && radius > c.preprocess.min_range && radius <= max_output_range_m,
        "map_output_range_m must be above lidar.min_range_m and at most 10 m");
  const double radius2 = radius * radius;
  const double min2 = c.preprocess.min_range * c.preprocess.min_range;
  const double max2 = c.preprocess.max_range * c.preprocess.max_range;
  check(c.T_I_L.matrix().isApprox(Eigen::Matrix4d::Identity(),1.e-8), "merged base frame required");
  uint64_t export_skipped = 0, export_kept = 0;
  std::cerr << "Map output radius=" << radius << " m, pose range=" << c.preprocess.max_range << " m\n";
  // BiasInitializer triggers strictly after t_init. Feed it the verified
  // interval, ending at the first accepted cloud, once and only once.
  c.imu.t_init = still_s - 1e-6;
  c.print_timing = c.print_dashboard = c.print_debug = c.publish_all_clouds = false;
  auto p = std::make_shared<Pipeline>(c);
  Synchronizer sync(p);
  Pose pose = Pose::Identity(), prev = pose, lastkey = pose;
  uint64_t stamp = 0, pointstamp = 0, keytime = 0;
  int nout = 0, keys = 0, refkeys = 0;
  IntensityPointcloud registered;
  p->registerPublisher<V3>([](const auto&, const auto&, const auto&, const auto&) {});
  p->registerPublisher<IntensityPointcloud>(
      [&](const IntensityPointcloud& m, const Header& h, const auto&, const auto&) {
        registered = m;
        pointstamp = h.stamp;
      });
  p->registerPublisher<Odometry>(
      [&](const Odometry& od, const Header& h, const auto&, const auto&) {
        stamp = h.stamp;
        pose.linear() = od.pose.quaternion().toRotationMatrix();
        pose.translation() = od.pose.translation();
        ++nout;
      });
  auto frames = output(dir / "keyframes.bin"), traj = output(dir / "poses.csv"),
       log = output(dir / "sync.csv");
  traj << std::fixed << std::setprecision(9)
       << "ns,x,y,z,qx,qy,qz,qw,key,has_ref,rx,ry,rz,rqx,rqy,rqz,rqw\n";
  log << "start_ns,end_ns,n,ring_lt96,ring_ge96,output\n";
  size_t imu = 0, ref = 0;
  std::optional<StaticSeed> seed;
  uint64_t warmup_points = 0, seed_end = 0;
  auto vertical = output(dir / "vertical.csv");
  vertical << "ns,up_x,up_y,up_z,tilt_error_deg\n";
  int64_t lastend = 0;
  uint64_t input = 0, excluded = 0, kept = 0, submitted = 0, outside = 0, unmatched = 0;
  int packets = 0, windows = 0, onegroup = 0, missing = 0, initial = 0;
  std::map<int64_t, Window> pending;
  auto flush = [&]() {
    auto it = pending.begin();
    auto& w = it->second;
    int64_t start = std::max(it->first, int64_t(imus.front().stamp));
    check(w.last > start && start >= lastend, "non-monotonic point window");
    if (lastend && start - lastend > period / 2) ++missing;
    lastend = w.last;
    if (!seed) {
      seed = stationary(imus, w.last, still_ns);
      if (!seed) {
        check(uint64_t(w.last) - imus.front().stamp < 20000000000ULL,
              "no stationary gravity window in first 20 s; hold still before moving");
        warmup_points += w.points.size();
        log << start << ',' << w.last << ',' << w.points.size() << ',' << w.low << ','
            << w.high << ",0\n";
        ++windows;
        ++initial;
        if (!w.low || !w.high) ++onegroup;
        pending.erase(it);
        return;
      }
      imu = seed->begin;
      seed_end = w.last;
      std::cerr << "Gravity seed samples=" << seed->count << " acc=" << seed->acc.transpose()
                << " gyro=" << seed->gyro.transpose() << "\n";
    }
    StampedIntensityPointcloud cloud;
    cloud.stamp = start;
    cloud.end_stamp = w.last;
    cloud.resize(w.points.size());
    int k = 0;
    for (const auto& r : w.points) cloud.data().col(k++) << r.x, r.y, r.z, r.dt, r.i;
    submitted += k;
    ++windows;
    if (!w.low || !w.high) ++onegroup;
    while (imu < imus.size() && (!imu || imus[imu - 1].stamp < cloud.end_stamp))
      sync.addImu(imus[imu++]);
    V3 up = V3::UnitZ();
    if (tilt_weight > 0.) {
      up = verticalAt(imus, attitudes, imu-1, cloud.end_stamp);
      if (!nout)
        check(up.dot(seed->acc.normalized()) > std::cos(.05236),
              "static IMU orientation disagrees with measured gravity by over 3 degrees");
      p->setVertical(up, tilt_weight);
    }
    int before = nout;
    sync.addPointcloud(cloud);
    log << start << ',' << w.last << ',' << k << ',' << w.low << ',' << w.high << ','
        << nout - before << '\n';
    if (before == nout) {
      if (nout)
        ++unmatched;
      else
        ++initial;
    } else {
      check(nout == before + 1 && stamp == cloud.end_stamp && pose.matrix().allFinite(),
            "invalid pose output");
      check(nout == 1 || (pose.translation() - prev.translation()).norm() < 2.,
            "pose jump over 2 m");
      prev = pose;
      if (tilt_weight > 0.) {
        const double cosine = std::clamp((pose.linear()*up).z(), -1., 1.);
        vertical << stamp << ',' << up.x() << ',' << up.y() << ',' << up.z() << ','
                 << std::acos(cosine)*180./M_PI << '\n';
      }
      Pose refPose = Pose::Identity();
      bool match = false;
      while (ref + 1 < reference.size() && reference[ref + 1].ns < int64_t(stamp)) ++ref;
      if (ref + 1 < reference.size() && reference[ref].ns <= int64_t(stamp) &&
          reference[ref + 1].ns - reference[ref].ns < 250000000) {
        refPose = interpolate(reference[ref], reference[ref + 1], stamp);
        match = true;
      }
      int key = -1;
      if (live) preview->pose(pose);
      const Pose delta = lastkey.inverse() * pose;
      bool keyframe = !keys || delta.translation().norm() > .32 ||
          Eigen::AngleAxisd(delta.linear()).angle() > .175 || stamp - keytime >= 4000000000ULL;
      bool snapshot = live && (nout == 1 || nout % 4 == 0);
      if (stamp == pointstamp && (keyframe || snapshot)) {
        Voxels vox(.06);
        vox.m.reserve(24000);
        const auto& m = registered.data();
        // The pinned BIEVR filterMinMaxRange preserves input order and
        // intensity. Match its accepted raw samples to the deskewed output
        // of this same scan. Never include far hits in voxel averages.
        Eigen::Index j = 0;
        for (const auto& sample : w.points) {
          const double d2 = sample.x*sample.x + sample.y*sample.y + sample.z*sample.z;
          if (d2 < min2 || d2 > max2) continue;
          check(j < m.cols() && m(3,j) == sample.i, "registered cloud order mismatch");
          const auto u = m.col(j++);
          check(u.allFinite(), "nonfinite registered point");
          if (!inOutputRange(d2, u.head<3>(), pose.translation(), radius2)) {
            ++export_skipped;
            continue;
          }
          ++export_kept;
          vox.add({float(u[0]), float(u[1]), float(u[2]), float(u[3])});
        }
        check(j == m.cols(), "registered cloud length mismatch");
        auto pts = vox.cloud();
        if (snapshot) preview->update(pts,packets,windows,missing,onegroup,imu_gap);
        if (keyframe) {
          uint32_t count = pts.size();
          check(count > 0, "empty keyframe");
          frames.write((char*)&count, sizeof count);
          frames.write((char*)pts.data(), count * sizeof(Pt));
          key = keys++;
          keytime = stamp;
          lastkey = pose;
          if (match) ++refkeys;
        }
      }
      traj << stamp;
      dumpPose(traj, pose);
      traj << ',' << key << ',' << match;
      dumpPose(traj, refPose);
      traj << '\n';
    }
    if (windows % 250 == 0) {
      traj.flush();
      log.flush();
      std::cerr << "windows=" << windows << " poses=" << nout << " keys=" << keys
                << " xyz=" << pose.translation().transpose() << "\n";
    }
    pending.erase(it);
  };
  if (!live) q = query("/LIDAR/POINTS");
  while (live ? inputFrame.next() : next(q)) {
    if (live && inputFrame.isImu()) {
      ingest(inputFrame.read<sensor_msgs::msg::Imu>());
      continue;
    }
    auto m = live ? inputFrame.read<sensor_msgs::msg::PointCloud2>()
                  : decode<sensor_msgs::msg::PointCloud2>(q);
    ++packets;
    check(m.point_step == 26 && !m.is_bigendian && size_t(m.width) * m.height * 26 == m.data.size(),
          "unsupported point layout");
    auto field = [&](std::string name, unsigned off, unsigned type) {
      for (auto& f : m.fields)
        if (f.name == name && f.offset == off && f.datatype == type) return;
      throw std::runtime_error("M20 point field mismatch " + name);
    };
    field("x", 0, 7);
    field("y", 4, 7);
    field("z", 8, 7);
    field("intensity", 12, 7);
    field("ring", 16, 4);
    field("timestamp", 18, 8);
    unsigned byRing[192] = {};
    int64_t latest = 0;
    for (size_t j = 0; j < m.data.size(); j += 26) {
      const auto* ptr = m.data.data() + j;
      const unsigned ring = conv_detail::readAt<uint16_t>(ptr + 16);
      check(ring < 192, "unexpected M20 ring");
      ++input;
      if (byRing[ring]++ % stride) {
        ++excluded;
        continue;
      }
      float v[4];
      memcpy(v, ptr, 16);
      double t = conv_detail::readAt<double>(ptr + 18);
      if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2]) ||
          !std::isfinite(v[3]) ||
          (std::abs(v[0]) <= .66 && std::abs(v[1]) <= .50 && v[2] >= -.38 && v[2] <= .55)) {
        ++excluded;
        continue;
      }
      check(std::isfinite(t) && t > 0 && t < 9e9, "invalid per-point seconds");
      // Both heads share the same acquisition clock. Apply the common
      // correction before binning, IMU coverage tests and deskew.
      int64_t ns = std::llround(t * 1e9) + offset_ns;
      if (imus.empty() || ns <= int64_t(imus.front().stamp) ||
          (!live && ns > int64_t(imus.back().stamp))) {
        ++outside;
        continue;
      }
      latest = std::max(latest, ns);
      int64_t base = (ns - 1) / period * period;
      check(base >= lastend, "point later than reorder buffer; refusing partial map");
      (ring < 96 ? front : rear).apply(v);
      auto& w = pending[base];
      if (w.points.empty()) w.points.reserve(110000 / stride);
      w.points.push_back(
          {v[0], v[1], v[2], (ns - std::max(base, int64_t(imus.front().stamp))) * 1e-9, v[3], ring >= 96});
      w.last = std::max(w.last, ns);
      if (ring < 96)
        ++w.low;
      else
        ++w.high;
      ++kept;
    }
    // Watermark comes only from point acquisition times, not the ROS header.
    while (!pending.empty() && pending.begin()->first + period <= latest - 250000000 &&
           pending.begin()->second.last <= int64_t(imus.back().stamp)) flush();
    check(pending.size() < 20, "IMU lag or timestamp mismatch");
  }
  if (!live) {
    sqlite3_finalize(q);
    sqlite3_close(db);
  } else {
    check(imus.size() > 100, "missing live IMU");
    // The last packet can extend past the last IMU. Clip only that unsupported suffix.
    for (auto it = pending.begin(); it != pending.end();) {
      auto& w = it->second;
      int64_t base = std::max(it->first, int64_t(imus.front().stamp));
      w.last = 0;
      std::erase_if(w.points, [&](const Sample& p) {
        int64_t ns = base + std::llround(p.dt * 1e9);
        if (ns > int64_t(imus.back().stamp)) {
          ++outside;
          --kept;
          if (p.upper) --w.high; else --w.low;
          return true;
        }
        w.last = std::max(w.last, ns);
        return false;
      });
      if (w.points.empty()) it = pending.erase(it);
      else ++it;
    }
  }
  // A final packet sometimes ends a few microseconds into the next bin.
  // Fold that fragment into its predecessor without changing point timestamps.
  int tailMerged = 0;
  if (pending.size() >= 2) {
    auto last = std::prev(pending.end()), prior = std::prev(last);
    auto& end = last->second;
    auto& before = prior->second;
    if (last->first - prior->first == period &&
        (end.last - last->first < 5000000 || end.points.size() < 100)) {
      for (auto sample : end.points) {
        sample.dt += (last->first - std::max(prior->first, int64_t(imus.front().stamp))) * 1e-9;
        before.points.push_back(sample);
      }
      before.low += end.low;
      before.high += end.high;
      before.last = end.last;
      tailMerged = end.points.size();
      pending.erase(last);
    }
  }
  while (!pending.empty()) flush();
  check(seed.has_value(), "incomplete static IMU seed: hold still at the start");
  frames.close();
  traj.close();
  log.close();
  auto stat = output(dir / "stats.txt");
  stat << "tail_points_folded " << tailMerged << "\npackets " << packets << "\nimu " << imus.size()
       << "\nimu_gaps_gt25ms " << imu_gap << "\nimu_duplicate " << duplicates << "\npoints "
       << input << "\nfiltered " << excluded << "\noutside_imu " << outside
       << "\nselected " << kept - warmup_points
       << "\nsubmitted " << submitted << "\nwindows " << windows << "\none_ring_group " << onegroup
       << "\nwarmup_points " << warmup_points << "\nstatic_samples " << seed->count
       << "\nstatic_end_ns " << seed_end << "\nstatic_acc_rms " << seed->acc_rms
       << "\nstatic_gyro_rms " << seed->gyro_rms << "\ntilt_weight " << tilt_weight
       << "\npose_range_m " << c.preprocess.max_range << "\nmap_output_range_m " << radius
       << "\nexport_range_skipped " << export_skipped << "\nexport_kept " << export_kept
       << "\nlidar_to_imu_ms " << offset_ms
       << "\nfront_roll_deg " << settings["front_tilt_deg"][0].as<double>()
       << "\nfront_pitch_deg " << settings["front_tilt_deg"][1].as<double>()
       << "\nrear_roll_deg " << settings["rear_tilt_deg"][0].as<double>()
       << "\nrear_pitch_deg " << settings["rear_tilt_deg"][1].as<double>()
       << "\nwindow_gaps " << missing << "\ninitial " << initial << "\nmissing_output " << unmatched
       << "\nposes " << nout << "\nkeyframes " << keys << "\nreference_keys " << refkeys << '\n';
  stat.close();
  check(
      kept == submitted + warmup_points && input == excluded + kept + outside && nout > 5 &&
      keys > 2 && !unmatched,
      "sync or mapping incomplete; see stats.txt");
  std::cerr << "done: packets=" << packets << " windows=" << windows << " outputs=" << nout
            << " keys=" << keys << " missing=" << unmatched << " IMU gaps=" << imu_gap << "\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << "mapping failed: " << e.what() << '\n';
  return 1;
}
