#pragma once
#include "cloud.hpp"
#include <algorithm>
#include <array>
#include <filesystem>
#include <map>
#include <sstream>
#include <tuple>

namespace m20 {
struct Key {
  int64_t ns;
  Pose odom, ref;
  bool match;
  double length;
  Cloud pts;
};

// A common frame tilt is invisible to a loop constraint. Each key's
// synchronized, body-frame IMU vertical gives one estimate of world up.
// Give each visited volume one vote, so a long stop cannot dominate.
struct Alignment {
  Pose transform = Pose::Identity();
  size_t samples = 0, blocks = 0;
  double tilt = 0., spread = 0.;
  bool applied = false;
};
inline Alignment alignGravity(const std::filesystem::path& dir, const std::vector<Key>& keys,
                              const std::vector<Pose>& poses) {
  Alignment out;
  std::ifstream input(dir/"vertical.csv");
  std::string row;
  std::getline(input,row);
  std::map<std::tuple<int,int,int>,std::pair<Vec,int>> bins;
  size_t next = 0;
  while (next<keys.size() && std::getline(input,row)) {
    std::replace(row.begin(),row.end(),',',' ');
    std::istringstream in(row);
    int64_t ns;
    Vec up;
    if (!(in>>ns>>up.x()>>up.y()>>up.z()) || !up.allFinite() || std::abs(up.norm()-1.)>.01)
      throw std::runtime_error("bad synchronized gravity sample");
    while (next<keys.size() && keys[next].ns<ns) ++next;
    if (next==keys.size() || keys[next].ns!=ns) continue;
    const Pose& p = poses[next++];
    const Vec vertical = p.linear()*up.normalized();
    if (vertical.z()<std::cos(.035)) continue;  // dynamic tilt outliers
    const Vec xyz = p.translation();
    const auto id=cell(xyz.x(),xyz.y(),xyz.z(),.5);
    auto& bin = bins[{id.x,id.y,id.z}];
    if (!bin.second) bin.first.setZero();
    bin.first+=vertical;
    ++bin.second;
    ++out.samples;
  }
  std::vector<Vec> votes;
  Vec sum=Vec::Zero();
  for (const auto& [_,bin]:bins) {
    if (bin.second<2) continue;
    votes.push_back(bin.first.normalized());
    sum+=votes.back();
  }
  out.blocks=votes.size();
  if (votes.size()<8 || 2*out.samples<keys.size()) return out;
  Vec up=sum.normalized();
  // Huber consensus, independent of floor heights or travel direction.
  for (int i=0;i<4;++i) {
    sum.setZero();
    for (const Vec& v:votes) sum+=v/std::max(.01,(v-up).norm());
    up=sum.normalized();
  }
  for (const Vec& v:votes) out.spread+=(v-up).squaredNorm();
  out.spread=std::sqrt(out.spread/votes.size());
  out.tilt=std::atan2(up.head<2>().norm(),up.z());
  if (out.spread>.0175 || out.tilt>.0262 ||
      out.tilt<2*out.spread/std::sqrt(double(votes.size()))) return out;
  out.transform.linear()=Eigen::Quaterniond::FromTwoVectors(up,Vec::UnitZ()).toRotationMatrix();
  const Vec pivot=poses.front().translation();
  out.transform.translation()=pivot-out.transform.linear()*pivot;
  out.applied=true;
  return out;
}

// A coarse cubemap is just an index: verify the actual transverse ray
// distance as well. Take the nearest hit in a bin to respect occlusion.
struct DepthImage {
  static constexpr int side=160;
  struct Hit { Eigen::Vector3f point; float d2=1.e9f; };
  std::vector<Hit> depth=std::vector<Hit>(6*side*side);
  void clear() { for (auto& h:depth) h.d2=1.e9f; }
  int index(const Eigen::Vector3f& v) const {
    Eigen::Index a;
    const float mag=v.cwiseAbs().maxCoeff(&a);
    if (mag<1.e-5f) return -1;
    auto coord=[&](int axis) {
      return std::clamp(int((1+v[axis]/mag)*(.5f*side)),0,side-1);
    };
    return ((2*a+(v[a]<0))*side+coord((a+1)%3))*side+coord((a+2)%3);
  }
  void add(const Eigen::Vector3f& v) {
    int i=index(v);
    if (i>=0 && v.squaredNorm()<depth[i].d2) depth[i]={v,v.squaredNorm()};
  }
  bool through(const Eigen::Vector3f& v) const {
    int i=index(v);
    if (i<0) return false;
    // A ray can land across a bin boundary. Test actual perpendicular
    // distance within half a map voxel. A nearer return in the central
    // bin, or on a matching ray, vetoes the entire observation.
    const float far=v.norm()+.35f;
    if (depth[i].d2<=far*far) return false;
    const int x=i%side, y=(i/side)%side;
    bool passage=false;
    for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
      if (x+dx<0 || x+dx>=side || y+dy<0 || y+dy>=side) continue;
      const auto& h=depth[i+dy*side+dx];
      if (h.d2>=1.e9f || v.cross(h.point).squaredNorm()>=.05f*.05f*h.d2) continue;
      if (h.d2<=far*far) return false;
      passage=true;
    }
    return passage;
  }
};

struct TrackHit {
  int first=-1,last=-1,views=0,near=0;
  bool self=false;
  void observe(int id, bool close) {
    if (first<0) first=id;
    if (last!=id) { ++views; last=id; }
    if (!close) near=-1;
    else if (near>=0) ++near;
  }
};
struct Candidate {
  Cell id;
  Vec world;
  int first, last, clear=0;
  bool near;
  Vec origin=Vec::Zero();
  bool baseline=false;
};
struct CleanMap {
  Voxels all{.10};
  std::unordered_map<Cell,TrackHit,Hash> history;
  size_t suspect=0, body=0, transient=0;
  void accumulate(const std::vector<Key>& keys, const std::vector<Pose>& poses) {
    for (size_t i=0;i<keys.size();++i) {
      const Pose body=keys[i].odom.inverse();
      for (const Pt& hit:keys[i].pts) {
        const Vec q=body*xyz(hit);
        const Pt p=point(poses[i]*q,hit.i);
        all.add(p);
        // Deskew changes the body coordinates of moving legs. A close hit
        // alone is never grounds for deletion.
        const bool near=std::abs(q.x())<.85 && std::abs(q.y())<.5 && q.z()>-.55 && q.z()<.55;
        history[cell(p.x,p.y,p.z,10.)].observe(i,near);
      }
    }
  }
  void filter(const std::vector<Key>& keys, const std::vector<Pose>& poses) {
    // Short-lived occupancy is only a candidate. A stable neighbouring
    // surface has priority, including stair edges and thin structures.
    std::unordered_map<Cell,std::vector<Candidate>,Hash> tiles;
    auto age=[&](const TrackHit& h) {return keys[h.last].ns-keys[h.first].ns;};
    for (const auto& [id,h]:history) {
      if (age(h)>=3000000000LL) continue;
      const Vec q=xyz(all.m.at(id).get());
      bool persistent=false;
      for (int x=-1;x<=1 && !persistent;++x)
        for (int y=-1;y<=1 && !persistent;++y)
          for (int z=-1;z<=1;++z) {
            const Cell n{id.x+x,id.y+y,id.z+z};
            const auto it=history.find(n);
            if (it!=history.end() && age(it->second)>=3000000000LL &&
                (xyz(all.m.at(n).get())-q).squaredNorm()<.10*.10) {
              persistent=true;
              break;
            }
          }
      if (persistent) continue;
      ++suspect;
      tiles[cell(q.x(),q.y(),q.z(),1./3.)].push_back({id,q,h.first,h.last,0,h.near>0});
    }
    if (!suspect) return;
    std::array<DepthImage,2> image;
    for (size_t i=0;i<keys.size();++i) {
      const Vec pos=poses[i].translation();
      const Cell base=cell(pos.x(),pos.y(),pos.z(),1./3.);
      std::array<Vec,2> origins{poses[i]*Vec(.32028,0,-.013),poses[i]*Vec(-.32028,0,-.013)};
      for (auto& view:image) view.clear();
      const Pose transform=poses[i]*keys[i].odom.inverse();
      for (const auto& p:keys[i].pts) {
        const Vec q=transform*xyz(p);
        for (int j=0;j<2;++j) image[j].add((q-origins[j]).cast<float>());
      }
      for (int x=-2;x<=2;++x) for (int y=-2;y<=2;++y) for (int z=-2;z<=2;++z) {
        auto block=tiles.find({base.x+x,base.y+y,base.z+z});
        if (block==tiles.end()) continue;
        for (auto& c:block->second) {
          if (c.clear>=4 && c.baseline) continue;
          if (keys[i].ns>keys[c.first].ns-5000000000LL &&
              keys[i].ns<keys[c.last].ns+5000000000LL) continue;
          const double d2=(c.world-pos).squaredNorm();
          if (d2<1.2*1.2 || d2>36.) continue;
          // The merged cloud has no per-hit head label. Require passage
          // under BOTH origin hypotheses, never infer free space from silence.
          if (!image[0].through((c.world-origins[0]).cast<float>()) ||
              !image[1].through((c.world-origins[1]).cast<float>())) continue;
          if (!c.clear) c.origin=pos;
          if ((pos-c.origin).squaredNorm()>.5*.5) c.baseline=true;
          ++c.clear;
        }
      }
    }
    for (const auto& [_,block]:tiles) for (const auto& c:block) {
      if (c.clear<4 || !c.baseline) continue;
      auto& h=history.at(c.id);
      h.self=c.near;
      if (c.near) ++body;
      else ++transient;
      h.views=0;
    }
  }
  Voxels exportCloud(bool onlyBody=false) const {
    Voxels vox(.10);
    for (const auto& [id,centroid]:all.m) {
      const auto& h=history.at(id);
      if (h.views || (onlyBody && !h.self)) vox.m.emplace(id,centroid);
    }
    return vox;
  }
};
}  // namespace m20
