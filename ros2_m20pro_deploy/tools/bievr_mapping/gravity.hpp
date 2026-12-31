#pragma once
#include <bievr_lio/common.h>
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

namespace m20 {
using bievr::ImuMeasurement;
using bievr::V3;

// The driver has already translated and rotated each return into the
// common body frame. Only apply residual tilt about that head's centre.
struct HeadTilt {
  Eigen::Matrix3d R;
  V3 centre;
  bool enabled;

  HeadTilt(double x, double roll_deg, double pitch_deg)
      : centre(x, 0., -.013), enabled(roll_deg != 0. || pitch_deg != 0.) {
    if (!(std::abs(roll_deg) <= 5. && std::abs(pitch_deg) <= 5.))
      throw std::runtime_error("invalid residual head tilt in degrees");
    constexpr double rad = 0.017453292519943295;
    R = Eigen::AngleAxisd(pitch_deg*rad, V3::UnitY()) *
        Eigen::AngleAxisd(roll_deg*rad, V3::UnitX());
  }
  void apply(float* xyz) const {
    if (!enabled) return;
    Eigen::Map<Eigen::Vector3f> v(xyz);
    const V3 corrected = centre + R*(v.cast<double>()-centre);
    v = corrected.cast<float>();
  }
};

// Evaluate only the contiguous interval ending at this scan, even when
// replay has already loaded all later IMUs. The static checks follow Super-LIO.
struct StaticSeed {
  size_t begin, count;
  V3 acc, gyro;
  double acc_rms, gyro_rms;
};

inline std::optional<StaticSeed> stationary(const std::vector<ImuMeasurement>& imu,
                                            uint64_t end, uint64_t duration) {
  if (imu.empty() || end < duration || imu.front().stamp > end-duration) return {};
  auto first = std::upper_bound(imu.begin(), imu.end(), end-duration,
      [](uint64_t t, const ImuMeasurement& m){ return t < m.stamp; }) - 1;
  StaticSeed seed{size_t(first-imu.begin()), 0, V3::Zero(), V3::Zero(), 0., 0.};
  uint64_t prev = 0;
  for (auto it = first; it != imu.end() && it->stamp <= end; ++it) {
    if ((prev && (it->stamp <= prev || it->stamp-prev > 25000000)) ||
        !it->gyro.allFinite() || !it->acc.allFinite() || it->gyro.norm() > .06) return {};
    prev = it->stamp;
    ++seed.count;
    const V3 da = it->acc-seed.acc, dw = it->gyro-seed.gyro;
    seed.acc += da/seed.count;
    seed.gyro += dw/seed.count;
    seed.acc_rms += da.dot(it->acc-seed.acc);
    seed.gyro_rms += dw.dot(it->gyro-seed.gyro);
  }
  if (end-prev > 25000000 || seed.count < duration*1e-7) return {};
  seed.acc_rms = std::sqrt(seed.acc_rms/seed.count);
  seed.gyro_rms = std::sqrt(seed.gyro_rms/seed.count);
  if (std::abs(seed.acc.norm()-9.81) > .6 || seed.gyro.norm() > .035 ||
      seed.acc_rms > .35 || seed.gyro_rms > .025) return {};
  return seed;
}

// Fused IMU orientation maps the body into its own navigation frame.
// Only use its vertical. Absolute heading has no role in the map.
inline V3 verticalAt(const std::vector<ImuMeasurement>& imu,
                     const std::vector<Eigen::Quaterniond>& attitude,
                     size_t hi, uint64_t stamp) {
  if (!hi || hi >= imu.size() || hi >= attitude.size() ||
      imu[hi-1].stamp > stamp || imu[hi].stamp < stamp ||
      imu[hi].stamp <= imu[hi-1].stamp || imu[hi].stamp-imu[hi-1].stamp > 25000000)
    throw std::runtime_error("no synchronized attitude for scan");
  double ratio = double(stamp-imu[hi-1].stamp)/(imu[hi].stamp-imu[hi-1].stamp);
  return attitude[hi-1].slerp(ratio,attitude[hi]).conjugate()*V3::UnitZ();
}
}  // namespace m20
