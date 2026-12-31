#include <gtest/gtest.h>
#include "../src/m20_scan_windows.hpp"

namespace {
using Sync = scan_planner::M20ScanWindows;
using Bytes = std::vector<std::uint8_t>;
constexpr auto origin = 1790000000000000000LL;
constexpr auto correction = 22000000LL;
constexpr auto dt = Sync::period;
constexpr auto start = origin - 2000000LL;

void append(Bytes& packet, int sweep, bool rear, int samples=1200) {
  for (int i=0; i<samples; ++i) {
    const auto t = start + sweep*dt + 10000 + i*dt/samples;
    const auto n=packet.size();
    packet.resize(n+26);
    double seconds=t*1.e-9;
    std::uint16_t ring=rear?96:0;
    float xyz[3]={1.f,.3f,-.1f};
    std::memcpy(packet.data()+n,xyz,sizeof(xyz));
    std::memcpy(packet.data()+n+16,&ring,2);
    std::memcpy(packet.data()+n+18,&seconds,8);
  }
}

TEST(M20Scan, RearBurstAndFrontOnlyUseHardwareClock) {
  Sync sync;
  sync.configure(22.,{1.,0.,0.,0.});
  int count=0;
  auto check=[&](const Sync::Window& w) {
    ++count;
    EXPECT_EQ(w.count[0],1200u);
    EXPECT_EQ(w.count[1],1200u);
    EXPECT_EQ(w.bytes.size(),2400*26u);
    EXPECT_NEAR(w.last, start+(count+1)*dt+correction, 100000.);
    double raw;
    std::memcpy(&raw,w.bytes.data()+18,8);
    EXPECT_NEAR(raw*1.e9,start+count*dt+10000,512.);
    float z;
    std::memcpy(&z,w.bytes.data()+8,4);
    EXPECT_GT(z,-.1f);
  };
  for(int i=0;i<8;++i) {
    Bytes chunk;
    append(chunk,i,false);
    if(i%2) { append(chunk,i-1,true); append(chunk,i,true); }
    ASSERT_TRUE(sync.push(chunk.data(),chunk.size(),origin+(i+1)*dt,check));
    if(i==2) { EXPECT_EQ(count,0); }
  }
  EXPECT_EQ(count,6);
}

TEST(M20Scan, RejectMissingHeadReplayBadTimeAndIncompleteWindows) {
  Sync sync;
  sync.configure(0.,{0.,0.,0.,0.});
  EXPECT_THROW(sync.configure(120.,{0.,0.,0.,0.}),std::invalid_argument);
  EXPECT_THROW(sync.configure(0.,{0.,0.,8.,0.}),std::invalid_argument);
  int count=0;
  auto emit=[&](const Sync::Window&){++count;};
  for(int i=0;i<5;++i) {
    Bytes chunk;
    append(chunk,i,false);
    if (i!=1) append(chunk,i,true,i==2?230:1200);
    sync.push(chunk.data(),chunk.size(),origin+(i+1)*dt,emit);
  }
  EXPECT_EQ(count,1);
  Bytes stale;
  append(stale,2,false); append(stale,2,true);
  sync.push(stale.data(),stale.size(),origin+5*dt,emit);
  EXPECT_EQ(count,1);
  EXPECT_FALSE(sync.push(stale.data(),stale.size()-1,origin+5*dt,emit));
  double bad=std::numeric_limits<double>::quiet_NaN();
  std::memcpy(stale.data()+18,&bad,8);
  EXPECT_FALSE(sync.push(stale.data(),stale.size(),origin+5*dt,emit));
  for(int i=6;i<28;++i) {
    Bytes chunk;
    append(chunk,i,false);
    sync.push(chunk.data(),chunk.size(),origin+(i+1)*dt,emit);
  }
  EXPECT_EQ(count,1);
}
}  // namespace
