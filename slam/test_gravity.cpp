#include "gravity.hpp"
#include "cloud.hpp"
#include <bievr_lio/ls_optimizer.h>
#include <iostream>

using namespace bievr;
static void require(bool condition) {
  if (!condition) throw std::runtime_error("gravity regression");
}

int main() {
  const V3 origin(70.,-20.,3.);
  const double bound = m20::max_output_range_m * m20::max_output_range_m;
  require(m20::inOutputRange(100., origin+V3(6.,8.,0.), origin, bound));
  require(!m20::inOutputRange(100.01, origin+V3(9.,0.,0.), origin, bound));
  require(!m20::inOutputRange(99., origin+V3(10.,0.,.1), origin, bound));
  require(!m20::inOutputRange(81., origin+V3(1.,0.,0.), origin, 64.));
  constexpr uint64_t second = 1000000000;
  std::vector<ImuMeasurement> im;
  for (int k = 0; k <= 1000; ++k)
    im.push_back({second + k*5000000ULL, V3(0.,0.,9.81), V3::Zero()});
  require(!m20::stationary(im, 4*second-1, 3*second));
  const auto seed = m20::stationary(im, 4*second, 3*second);
  require(seed && seed->count == 601);
  im[80].gyro.x() = .1;
  require(!m20::stationary(im, 4*second, 3*second));
  require(m20::stationary(im, 5*second, 3*second).has_value());
  im.erase(im.begin()+300, im.begin()+310);
  require(!m20::stationary(im, 5*second, 3*second));

  std::vector<Eigen::Quaterniond> q(im.size(), Eigen::Quaterniond::Identity());
  q[1] = Eigen::AngleAxisd(.2, V3::UnitY());
  const auto up = m20::verticalAt(im,q,1,second+2500000);
  require(up.isApprox(Eigen::AngleAxisd(-.1, V3::UnitY())*V3::UnitZ(), 1e-10));
  bool rejected = false;
  try { m20::verticalAt(im,q,300,im[300].stamp-1); }
  catch (const std::runtime_error&) { rejected = true; }
  require(rejected);

  float xyz[3]{.32028f,0.f,-.013f};
  m20::HeadTilt(.32028,1.,-.5).apply(xyz);
  require(std::abs(xyz[0]-.32028)<1e-6 && std::abs(xyz[2]+.013)<1e-6);

  // With no LiDAR correspondences, only tilt can change.
  BIEVRMap map(BIEVRMap::Config{});
  Pointcloud cloud;
  RegistrationConfig cfg;
  cfg.m20_tilt_weight = 1500.;
  Transform init = Transform::Identity();
  init.translation() = V3(7.,2.,3.);
  init.linear() = Eigen::AngleAxisd(1.2,V3::UnitZ()).toRotationMatrix();
  for (double a : {-.26, .18}) {
    cfg.m20_up = Eigen::AngleAxisd(-a,V3::UnitX()) * V3::UnitZ();
    LsqRegistration opt(map,cloud,cfg);
    const Transform out = opt.computeTransformation(init);
    require(out.translation().isApprox(init.translation(),1e-9));
    require(out.linear().isApprox(init.linear()*Eigen::AngleAxisd(a,V3::UnitX()),1e-5));
  }
  std::cout << "Static initialization, attitude timing, head pivot and tilt-only LM passed\n";
}
