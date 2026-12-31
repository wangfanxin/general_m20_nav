// Fixed-map BIEVR localization. The bag replay path never initializes DDS.
#include "gravity.hpp"
#include "icp.hpp"
#include "preview.hpp"
#include <bievr_lio/config_loader.h>
#include <bievr_lio/synchronizer.h>
#include <bievr_ros_common/conversions.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tbb/global_control.h>
#include <deque>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <map>
#include <sys/resource.h>

namespace loc {
using namespace bievr;
using namespace m20;
using Imu = sensor_msgs::msg::Imu;
using Scan = sensor_msgs::msg::PointCloud2;
using Guess = geometry_msgs::msg::PoseWithCovarianceStamped;
using Message = nav_msgs::msg::Odometry;
using Clock = std::chrono::steady_clock;
using Q = Eigen::Quaterniond;
using ns = uint64_t;
constexpr ns period = 100000000;
void require(bool ok, const char* what) {
  if (!ok) throw std::runtime_error(what);
}
Cloud readPrior(const std::string& file) {
  std::ifstream f(file,std::ios::binary);
  std::string line;
  bool fields=false, size=false, type=false, count=false, binary=false;
  size_t n=0;
  for (int i=0; i<30 && std::getline(f,line); ++i) {
    if (!line.empty() && line.back()=='\r') line.pop_back();
    fields |= line=="FIELDS x y z intensity";
    size |= line=="SIZE 4 4 4 4";
    type |= line=="TYPE F F F F";
    count |= line=="COUNT 1 1 1 1";
    if (line.starts_with("POINTS ")) n=std::stoull(line.substr(7));
    if (line=="DATA binary") { binary=true; break; }
  }
  require(fields && size && type && count && binary && n>=5000 && n<=6000000,
          "expected BIEVR binary XYZI prior");
  Cloud points(n);
  require(bool(f.read((char*)points.data(),n*sizeof(Pt))) && f.peek()==EOF,"truncated prior");
  for (auto& p: points) require(xyz(p).allFinite() && xyz(p).norm()<10000., "invalid prior point");
  return points;
}
struct Seed { Vec p; double yaw; };
Seed parse(const std::string& in) {
  std::string s=in;
  std::replace(s.begin(),s.end(),',',' ');
  std::istringstream str(s);
  double x,y,z,r,p,h;
  require(bool(str>>x>>y>>z>>r>>p>>h) && (str>>std::ws).eof() &&
          std::isfinite(x+y+z+r+p+h), "expected x,y,z,roll,pitch,yaw_degrees");
  return {Vec(x,y,z),h*M_PI/180.};
}
struct Bin {
  std::vector<std::array<double,5>> points;
  ns last=0;
  size_t count[2]={};
};
struct Tracker {
  const Cloud& prior;
  Seed start;
  const YAML::Node settings=YAML::LoadFile("mapper/m20.yaml");
  double weight=settings["gravity"]["tilt_weight"].as<double>();
  double seconds=settings["gravity"]["stationary_s"].as<double>();
  int64_t offset=0;
  ns phase=0;
  int stride;
  std::vector<HeadTilt> heads;
  std::vector<ImuMeasurement> imu;
  std::vector<Q> attitude;
  size_t cursor=0;
  std::map<ns,Bin> pending;
  ns through[2]={},done=0,first=0,lastPose=0;
  std::shared_ptr<Pipeline> pipe;
  std::unique_ptr<Synchronizer> sync;
  Vec previous=Vec::Zero();
  Q previousQ=Q::Identity();
  bool started=false;
  int accepted=0, published=0;
  std::function<void(const Message&)> emit;
  double support=0.;
  ns lastPacket=0;
  // BIEVR maintains a dense, rolling local map. The surveyed map is
  // immutable. Correct the local->world transform about the current body
  // origin, so a small yaw adjustment cannot swing the far end of a route.
  Surface surface;
  Cloud samples;
  ns sampleStamp=0;
  Q heading=Q::Identity();
  Vec shift=Vec::Zero();
  Vec anchor(const Vec& local,ns stamp) {
    require(sampleStamp==stamp && samples.size()>=250,"no deskewed scan");
    Vec body=heading*local+shift;
    Eigen::Matrix4d H=Eigen::Matrix4d::Zero();
    Eigen::Vector4d b=Eigen::Vector4d::Zero();
    double err=0.;
    size_t matched=0,total=0;
    for (const auto& v:samples) {
      Vec d=heading*(xyz(v)-local);
      if (d.squaredNorm()>144.) continue;
      ++total;
      Vec x=body+d;
      const Plane* plane=surface.nearest(x);
      if (!plane) continue;
      const Vec& normal=plane->normal;
      double r=normal.dot(x-plane->center);
      if (std::abs(r)>.16) continue;
      double w=.04/std::max(.04,std::abs(r));
      Eigen::Vector4d j;
      j<<normal,d.x()*normal.y()-d.y()*normal.x();
      H.noalias()+=w*j*j.transpose();
      b.noalias()+=w*j*r;
      ++matched;
      err+=r*r;
    }
    support=double(matched)/std::max<size_t>(1,total);
    require(matched>140 && support>.48 && err/matched<.075*.075,"lost prior map support");
    H.diagonal()+=Eigen::Vector4d(20.,20.,20.,300.);
    const Eigen::Vector4d correction=H.ldlt().solve(-b);
    require(correction.allFinite() && correction.head<3>().norm()<.095 &&
            std::abs(correction.w())<.035,"map innovation too large");
    body+=.4*correction.head<3>();
    heading=(Eigen::AngleAxisd(.4*correction.w(),Vec::UnitZ())*heading).normalized();
    shift=body-heading*local;
    return body;
  }
  explicit Tracker(const Cloud& cloud,Seed seed,int sample):prior(cloud),start(seed),stride(sample),surface(cloud,.42) {
    double ms=settings["lidar_to_imu_ms"].as<double>();
    require(weight>0. && std::isfinite(weight) && seconds>=1.8 && seconds<=10. &&
            std::abs(ms)<=100. && stride>=1 && stride<=4,"bad localization settings");
    offset=std::llround(ms*1.e6);
    // M20 heads scan on the hardware 100 ms grid. End each localization
    // window 2 ms before that boundary to keep the tail in the next bin.
    // Correct both the grid and point times. Keep sensor timestamps intact.
    phase=ns(offset+int64_t(2*period)-2000000)%period;
    for (const char* name:{"front_tilt_deg","rear_tilt_deg"}) {
      auto a=settings[name].as<std::vector<double>>();
      require(a.size()==2,"bad head tilt");
      heads.emplace_back(heads.empty()?.32028:-.32028,a[0],a[1]);
    }
    Config config;
    require(loadConfigFromYaml({"BIEVR-LIO/config/params.yaml","mapper/m20.yaml"},config),"config");
    auto& c=config.pipeline_config;
    require(c.T_I_L.matrix().isApprox(Eigen::Matrix4d::Identity(),1.e-8),"merged base frame required");
    c.map.max_size=150000;
    c.preprocess.downsample_resolution=.15; // Localization only. Mapping retains its 10 cm setting.
    c.imu.t_init=seconds-1.e-6;
    c.print_timing=c.print_dashboard=c.print_debug=c.publish_all_clouds=false;
    pipe=std::make_shared<Pipeline>(c);
    sync=std::make_unique<Synchronizer>(pipe);
    pipe->registerPublisher<V3>([](const auto&,const auto&,const auto&,const auto&){});
    pipe->registerPublisher<IntensityPointcloud>([this](const auto& pts,const Header& h,const auto&,const auto&){
      sampleStamp=h.stamp;
      samples.clear();
      const int step=std::max<int>(1,pts.size()/850);
      for (size_t k=0;k<pts.size();k+=step) samples.push_back(point(pts.data().col(k).template head<3>(),0));
    });
    pipe->registerPublisher<Odometry>([this](const auto& od,const Header& h,const auto&,const auto&){
      output(od,h.stamp);
    });
  }
  void lock(const Bin& b,const StaticSeed& seed,const V3& up) {
    require(up.dot(seed.acc.normalized())>std::cos(.05236),"inconsistent stationary attitude");
    const Q tilt=Q::FromTwoVectors(seed.acc.normalized(),Vec::UnitZ());
    const Q R=Eigen::AngleAxisd(start.yaw,Vec::UnitZ())*tilt;
    Cloud target;
    for (const auto& p:prior) {
      Vec pt=xyz(p)-start.p;
      if (pt.squaredNorm()<196.) target.push_back(point(pt,p.i));
    }
    Voxels sub(.14);
    for (const auto& v:b.points) {
      Vec x(v[0],v[1],v[2]);
      if (x.squaredNorm()<144.) sub.add(point(R*x,v[4]));
    }
    Fit fit=align(target,sub.cloud());
    std::cerr<<"initial ICP coverage="<<fit.coverage<<" rms="<<fit.rms<<" axis="<<fit.axis
             <<" shift="<<fit.travel<<" angle="<<fit.turn<<"\n";
    require(fit.valid && fit.coverage>.52 && fit.travel<.75 &&
            fit.change.linear()(2,2)>std::cos(.07),"unverified prior alignment; reset initial pose");
    shift=start.p+fit.change.translation();
    heading=Eigen::AngleAxisd(start.yaw+std::atan2(fit.change(1,0),fit.change(0,0)),Vec::UnitZ());
    cursor=seed.begin;
  }
  void output(const Odometry& od,ns stamp) {
    require(od.pose.matrix().allFinite(),"invalid BIEVR pose");
    const Vec p=anchor(od.pose.translation(),stamp);
    Q q=heading*od.pose.quaternion();
    require(od.pose.matrix().allFinite() && od.linear_velocity.allFinite() &&
            od.angular_velocity.allFinite() && stamp>lastPose,"lost map support");
    if (lastPose) {
      double dt=(stamp-lastPose)*1.e-9;
      const double step=(p-previous).norm(), rotation=previousQ.angularDistance(q);
      if (dt>=.18 || step>=3.5*dt+.04 || rotation>=5.*dt+.04) {
        std::cerr<<"jump ns="<<stamp<<" dt="<<dt<<" xyz="<<p.transpose()
                 <<" step="<<step<<" rotation="<<rotation<<" support="<<support<<"\n";
        throw std::runtime_error("odometry discontinuity");
      }
    }
    previous=p;previousQ=q;lastPose=stamp;
    if (++accepted<4) return;
    Message out;
    out.header.frame_id="world";
    out.child_frame_id="base_link";
    out.header.stamp=rclcpp::Time(int64_t(stamp));
    auto& pose=out.pose.pose;
    pose.position.x=p.x();pose.position.y=p.y();pose.position.z=p.z();
    pose.orientation.x=q.x();pose.orientation.y=q.y();pose.orientation.z=q.z();pose.orientation.w=q.w();
    Vec v=q*od.linear_velocity;
    auto& vel=out.twist.twist;
    vel.linear.x=v.x();vel.linear.y=v.y();vel.linear.z=v.z();
    vel.angular.x=od.angular_velocity.x();vel.angular.y=od.angular_velocity.y();vel.angular.z=od.angular_velocity.z();
    ++published;
    emit(out);
  }
  void onImu(const Imu& m) {
    ImuMeasurement v;
    msgToImuMeasurement(m,v);
    const auto& r=m.orientation;
    Q q(r.w,r.x,r.y,r.z);
    require(m.orientation_covariance[0]>=0. && std::abs(q.norm()-1.)<.02 &&
            v.gyro.allFinite() && v.acc.allFinite() && v.stamp,"bad IMU");
    if (!imu.empty()) {
      if (v.stamp==imu.back().stamp) return;
      require(v.stamp>imu.back().stamp && v.stamp-imu.back().stamp<=25000000,"IMU discontinuity");
    }
    imu.push_back(v);attitude.push_back(q.normalized());
    require(imu.size()<8000,"missing lidar");
    ready();
  }
  void onScan(const Scan& m) {
    if (imu.empty()) return;
    require(m.point_step==26 && !m.is_bigendian && m.data.size()==size_t(m.width)*m.height*26,
            "unsupported scan");
    for (const auto& field:std::initializer_list<std::tuple<std::string,unsigned,unsigned>>{
           {"x",0,7},{"y",4,7},{"z",8,7},{"intensity",12,7},{"ring",16,4},{"timestamp",18,8}}) {
      auto& [name,off,type]=field;
      require(std::any_of(m.fields.begin(),m.fields.end(),[&](const auto& f){
        return f.name==name && f.offset==off && f.datatype==type;
      }),"bad point layout");
    }
    unsigned byRing[192]={};
    for (size_t j=0;j<m.data.size();j+=26) {
      auto p=m.data.data()+j;
      auto ring=conv_detail::readAt<uint16_t>(p+16);
      require(ring<192,"bad ring");
      int side=ring>=96;
      double t=conv_detail::readAt<double>(p+18);
      require(t>0. && t<9.e9,"invalid point stamp");
      ns stamp=std::llround(t*1.e9)+offset;
      if (stamp<=imu.front().stamp) continue;
      through[side]=std::max(through[side],stamp);
      if (byRing[ring]++%stride) continue;
      ns bin=(stamp-1-phase)/period*period+phase;
      require(bin>=done,"late lidar point");
      float v[4];std::memcpy(v,p,sizeof v);
      if (!std::isfinite(v[0]+v[1]+v[2]+v[3]) ||
          (std::abs(v[0])<=.66 && std::abs(v[1])<=.50 && v[2]>=-.38 && v[2]<=.55)) continue;
      heads[side].apply(v);
      // Keep relative times as double. A float can round the last point
      // past IMU coverage, making upstream deskew revert to the prior pose.
      auto& b=pending[bin];
      if (b.points.empty()) b.points.reserve(115000/stride);
      b.points.push_back({v[0],v[1],v[2],(stamp-bin)*1.e-9,v[3]});
      b.last=std::max(b.last,stamp);
      ++b.count[side];
    }
    lastPacket=std::max(through[0],through[1]);
    require(pending.size()<9,"head or IMU stalled");
    ready();
  }
  void ready() {
    while (!pending.empty()) {
      auto it=pending.begin();
      auto& b=it->second;
      ns base=it->first;
      // Release only when both streams passed the boundary. Do not
      // extrapolate, relabel the time or wait for a fixed reorder delay.
      if (base+period>std::min(through[0],through[1]) || b.last>imu.back().stamp) break;
      require(!done || base==done,"missing scan interval");
      done=base+period;
      if (!first) first=base;
      if (!started) {
        auto seed=stationary(imu,b.last,std::llround(seconds*1.e9));
        require(base-first<20000000000ULL,"no static interval");
        if (!seed) { pending.erase(it);continue; }
        auto hi=std::lower_bound(imu.begin(),imu.end(),b.last,[](const auto& m,ns t){return m.stamp<t;});
        lock(b,*seed,verticalAt(imu,attitude,hi-imu.begin(),b.last));
      }
      require(b.count[0]>1000 && b.count[1]>1000,"incomplete dual scan");
      StampedIntensityPointcloud cloud;
      cloud.stamp=base;cloud.end_stamp=b.last;
      cloud.resize(b.points.size());
      size_t j=0;
      for (auto& a:b.points)
        cloud.data().col(j++)<<a[0],a[1],a[2],a[3],a[4];
      while (cursor<imu.size() && (!cursor || imu[cursor-1].stamp<b.last)) sync->addImu(imu[cursor++]);
      auto up=verticalAt(imu,attitude,cursor-1,b.last);
      pipe->setVertical(up,weight);
      sync->addPointcloud(cloud);
      require(!started || lastPose==b.last,"no synchronized pose");
      started=true;
      if (cursor>1200) {
        imu.erase(imu.begin(),imu.begin()+cursor-2);
        attitude.erase(attitude.begin(),attitude.begin()+cursor-2);
        cursor=2;
      }
      pending.erase(it);
    }
  }
};
int replay(const Cloud& map,Seed seed,int stride) {
  Tracker tracker(map,seed,stride);
  PipeFrame frame;
  int packets=0;
  std::cout<<"packet,elapsed_ms,published,ns,x,y,z,qx,qy,qz,qw,support,age_ms\n"<<std::fixed<<std::setprecision(8);
  double spent=0.;
  ns stamp=0;
  tracker.emit=[&](const Message& out){stamp=rclcpp::Time(out.header.stamp).nanoseconds();};
  while (frame.next()) {
    auto t0=Clock::now();
    if (frame.isImu()) tracker.onImu(frame.read<Imu>());
    else tracker.onScan(frame.read<Scan>());
    spent+=std::chrono::duration<double,std::milli>(Clock::now()-t0).count();
    if (!frame.isImu()) {
      auto& p=tracker.previous;auto& q=tracker.previousQ;
      std::cout<<++packets<<","<<spent<<","<<tracker.published<<","<<stamp<<","
        <<p.x()<<","<<p.y()<<","<<p.z()<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<","
        <<tracker.support<<","<<(stamp ? (int64_t(tracker.lastPacket)-int64_t(stamp))*1.e-6 : 0.)<<"\n";
      spent=0.;
    }
  }
  rusage ru{};getrusage(RUSAGE_SELF,&ru);
  std::cerr<<"BENCH "<<packets<<" "<<ru.ru_maxrss<<" "<<ru.ru_utime.tv_sec+ru.ru_utime.tv_usec*1.e-6
           <<" "<<ru.ru_stime.tv_sec+ru.ru_stime.tv_usec*1.e-6<<"\n";
  require(tracker.published>10,"no verified track");
  return 0;
}
int live(int argc,char**argv,const Cloud& prior,Seed seed,int stride) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("bievr_localize");
  auto publisher=node->create_publisher<Message>("/lio/odom",10);
  std::unique_ptr<Tracker> tracker;
  auto reset=[&](Seed next){
    tracker=std::make_unique<Tracker>(prior,next,stride);
    tracker->emit=[&](const Message& msg) {
      const double age=(node->now()-rclcpp::Time(msg.header.stamp)).seconds();
      if (age<-.02 || age>.22) {
        RCLCPP_WARN_THROTTLE(node->get_logger(),*node->get_clock(),2000,"Stale localization %.3f s, suppressed",age);
        return;
      }
      publisher->publish(msg);
    };
    RCLCPP_INFO(node->get_logger(),"Hold still for gravity alignment and map verification");
  };
  reset(seed);
  auto handle=[&](auto& m){
    if (!tracker) return;
    try {
      if constexpr (std::is_same_v<std::remove_cvref_t<decltype(m)>,Imu>) tracker->onImu(m);
      else tracker->onScan(m);
    } catch(const std::exception& e) {
      tracker.reset();
      RCLCPP_ERROR(node->get_logger(),"No odometry: %s. Wait stationary and reset /initialpose",e.what());
    }
  };
  auto imu=node->create_subscription<Imu>("/m20/imu",rclcpp::SensorDataQoS().keep_last(500),
    [&](const Imu& m){handle(m);});
  auto cloud=node->create_subscription<Scan>("/LIDAR/POINTS",rclcpp::SensorDataQoS().keep_last(5),
    [&](const Scan& m){handle(m);});
  auto init=node->create_subscription<Guess>("/initialpose",1,[&](const Guess& g){
    auto& o=g.pose.pose.orientation; auto& p=g.pose.pose.position;
    Q q(o.w,o.x,o.y,o.z);
    if (g.header.frame_id!="world" || !std::isfinite(p.x+p.y+p.z) || !(std::abs(q.norm()-1.)<.02)) return;
    auto R=q.normalized().toRotationMatrix();
    reset({Vec(p.x,p.y,p.z),std::atan2(R(1,0),R(0,0))});
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
} // namespace loc

int main(int argc,char**argv) try {
  loc::require(argc>=5,"bievr_localize --replay|--live prior.pcd x,y,z,roll,pitch,yaw_deg stride");
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism,2);
  auto map=loc::readPrior(argv[2]);
  auto seed=loc::parse(argv[3]);
  int stride=std::stoi(argv[4]);
  if (std::string(argv[1])=="--replay") return loc::replay(map,seed,stride);
  loc::require(std::string(argv[1])=="--live","bad mode");
  return loc::live(argc,argv,map,seed,stride);
} catch(const std::exception& e) {
  std::cerr<<"BIEVR localization failed: "<<e.what()<<"\n";
  return 1;
}
