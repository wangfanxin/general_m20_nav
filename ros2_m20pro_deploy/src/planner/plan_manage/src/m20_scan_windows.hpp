#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <stdexcept>
#include <vector>

namespace scan_planner {

// Driver packets can include zero or two rear sweeps. Use the same hardware
// clock, right-closed 100 ms windows and head corrections as BIEVR localize.cpp.
// Keep the original per-point timestamps intact. No host receipt time is used
// to advance a window or to give a replayed scan a fresh header.
class M20ScanWindows {
public:
  using Time = std::int64_t;
  static constexpr Time period = 100000000;
  static constexpr int step = 26;
  struct Window {
    std::vector<std::uint8_t> bytes;
    Time last = 0;
    Time first[2] = {INT64_MAX, INT64_MAX}, high[2] = {};
    unsigned count[2] = {};
    bool complete() const {
      for (int i=0; i<2; ++i)
        if (count[i] <= 1000 || high[i] - first[i] < period/2) return false;
      return true;
    }
  };

  void configure(double ms, const std::vector<double>& tilt) {
    if (!(std::abs(ms) <= 100.) || tilt.size()!=4)
      throw std::invalid_argument("Invalid M20 clock or head calibration");
    offset_ = std::llround(ms*1.e6);
    for (int h=0; h<2; ++h) {
      const double roll=tilt[2*h], pitch=tilt[2*h+1];
      if (!(std::abs(roll)<=5. && std::abs(pitch)<=5.))
        throw std::invalid_argument("Invalid M20 head angles");
      constexpr double rad=0.017453292519943295;
      heads_[h] = {std::cos(roll*rad),std::sin(roll*rad),
                   std::cos(pitch*rad),std::sin(pitch*rad),h ? -.32028 : .32028};
    }
  }

  void reset() {
    pending_.clear();
    through_[0]=through_[1]=0;
    warm_=false;
    // Preserve the consumed watermark across bad packets.
  }

  // Invoke emit only after both heads have crossed the window boundary.
  // A missing head, stale clock or malformed packet must eventually trigger
  // the existing guard timeout, never a synthetic "healthy" frame.
  template<class Emit>
  bool push(const std::uint8_t* data, std::size_t size, Time now, Emit emit) {
    if (!data || !size || size%step || size>max_bytes) return fail();
    Time key=-1;
    Window* bin=nullptr;
    for (std::size_t j=0; j<size; j+=step) {
      const auto* p=data+j;
      std::uint16_t ring;
      double sec;
      std::memcpy(&ring,p+16,2);
      std::memcpy(&sec,p+18,8);
      if (ring>=192 || !(sec>0 && sec<9.e9)) return fail();
      const int h=ring>=96;
      const Time t=std::llround(sec*1.e9)+offset_;
      if (t<=done_) continue;
      if (t>now+period || t<now-5*period) return fail();
      const Time end=((t-1-offset_+2000000)/period+1)*period-2000000+offset_;
      through_[h]=std::max(through_[h],t);
      if (key!=end) {
        key=end;
        bin=&pending_[end];
        if (pending_.size()>6) return fail();
        if (!bin->bytes.capacity()) bin->bytes.reserve(step*120000);
      }
      if (bin->bytes.size()>=max_bytes) return fail();
      float xyz[3];
      std::memcpy(xyz,p,sizeof(xyz));
      if (!std::isfinite(xyz[0]+xyz[1]+xyz[2])) continue;
      heads_[h].apply(xyz);
      bin->bytes.insert(bin->bytes.end(),p,p+step);
      std::memcpy(bin->bytes.data()+bin->bytes.size()-step,xyz,sizeof(xyz));
      ++bin->count[h];
      bin->first[h]=std::min(bin->first[h],t);
      bin->high[h]=std::max(bin->high[h],t);
      bin->last=std::max(bin->last,t);
    }
    bool good=true;
    while (!pending_.empty() && pending_.begin()->first<=std::min(through_[0],through_[1])) {
      auto it=pending_.begin();
      done_=it->first;
      const auto& w=it->second;
      // The first observed interval may start in the middle of a revolution.
      if (warm_) {
        if (w.complete() && now-w.last<=350000000) emit(w);
        else good=false;
      }
      warm_=true;
      pending_.erase(it);
    }
    return good;
  }

private:
  struct Head {
    double cr=1.,sr=0.,cp=1.,sp=0.,cx=0.;
    void apply(float* v) const {
      const double x=v[0]-cx, y=v[1], z=v[2]+.013;
      const double rz=sr*y+cr*z;
      v[0]=cx+cp*x+sp*rz;
      v[1]=cr*y-sr*z;
      v[2]=-.013-sp*x+cp*rz;
    }
  };
  bool fail() { reset(); return false; }
  static constexpr std::size_t max_bytes=step*320000;
  Head heads_[2];
  Time offset_=0, through_[2]={}, done_=0;
  bool warm_=false;
  std::map<Time,Window> pending_;
};
}  // namespace scan_planner
