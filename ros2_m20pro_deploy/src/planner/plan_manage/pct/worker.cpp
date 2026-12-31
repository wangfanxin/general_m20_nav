// SPDX-License-Identifier: GPL-2.0-or-later
// M20 CPU implementation of PCT tomography and traversability. See NOTICE.
#include "a_star/a_star_search.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
constexpr float res = .12f, dh = .40f, step = Astar::kMaxStep;
constexpr float preferred_height = .80f;
const float stand = 1.2f*res*std::tan(.40f);
struct Hit { float x, y, z; };
// Search annotations are independent of measured height and connectivity.
struct Surface {
  float x, y, z, cost, component, reference_z, other_cost, observed;
  float patch, floor_z;
  float search_z, search_cost, bump;
  // Truncated obstacle distance and cost before wall inflation. Independent
  // channels avoid mistaking a step or low ceiling for a nearby wall.
  float distance, terrain;
};
static_assert(sizeof(Surface)==15*sizeof(float));
struct Column {
  std::vector<Hit> points;
  std::vector<float> ground;
  std::vector<int> nodes;
};
void check(bool ok, const char* reason) {
  if (!ok) throw std::runtime_error(reason);
}
template <typename T>
std::vector<T> read_array(size_t count) {
  std::vector<T> a(count);
  check(fread(a.data(), sizeof(T), count, stdin) == count, "incomplete input");
  return a;
}
int index_of(float x) { return int(std::round(x / res)); }

#include "level_patches.h"
#include "terrain_cost.h"

void build(size_t count, float free_height, float clearance) {
  check(clearance >= .25f && clearance <= .33f, "invalid planning half width");
  check(free_height >= .65f && free_height <= preferred_height, "invalid walking clearance");
  check(count > 0 && count <= 10000000, "invalid point count");
  auto hits = read_array<Hit>(count);
  int x0=1000000, y0=x0, x1=-x0, y1=-y0;
  for (const auto& p : hits) {
    check(std::abs(p.x)<10000 && std::abs(p.y)<10000 && std::abs(p.z)<10000, "invalid coordinate");
    int x=index_of(p.x), y=index_of(p.y);
    x0=std::min(x0,x); x1=std::max(x1,x);
    y0=std::min(y0,y); y1=std::max(y1,y);
  }
  x0-=6; y0-=6;
  const int nx=x1-x0+7, ny=y1-y0+7;
  check(1LL*nx*ny<=4000000, "extent exceeds 4M cells");
  std::vector<Column> grid(nx*ny);
  auto at = [&](int x, int y) -> Column& { return grid[(y-y0)*nx+x-x0]; };
  for (auto p : hits) at(index_of(p.x),index_of(p.y)).points.push_back(p);

  // At each horizontal cut, the highest return below it is ground and
  // the first return above it is ceiling. Skip repeated cuts in the same
  // vertical interval, including the open interval above the last return.
  for (auto& col : grid) {
    auto& p=col.points;
    std::sort(p.begin(), p.end(), [](Hit a, Hit b){return a.z<b.z;});
    for (size_t i=0; i<p.size(); ++i) {
      const float ceiling=(i+1<p.size()) ? p[i+1].z : INFINITY;
      const float cut=std::ceil(p[i].z/dh)*dh;
      if (cut<ceiling && ceiling-p[i].z>free_height)
        col.ground.push_back(p[i].z);
    }
  }
  auto close_height = [](const Column& col, float z) {
    auto it=std::lower_bound(col.ground.begin(), col.ground.end(), z-step);
    return (it!=col.ground.end() && *it<=z+step) ? *it : INFINITY;
  };

  // Connected components are for selection and reachability previews. The
  // diagonal rule in Search requires the same orthogonal connectivity.
  std::vector<Surface> nodes;
  std::vector<int> parent;
  auto root = [&](int v) {
    while (parent[v] != v) {parent[v]=parent[parent[v]]; v=parent[v];}
    return v;
  };
  for (int y=y0+6; y<=y1; ++y) for (int x=x0+6; x<=x1; ++x) {
    auto& col=at(x,y);
    auto layers=col.ground;
    // Interpolate only a one-cell sampling hole, between opposite
    // measured supports. Never grow a surface from another inferred cell.
    for (auto d : {std::pair<int,int>{1,0}, {0,1}}) {
      for (float a: at(x+d.first,y+d.second).ground) {
        float b=close_height(at(x-d.first,y-d.second),a);
        if (std::abs(a-b)>.16f) continue;
        float z=(a+b)*.5f;
        if (std::any_of(layers.begin(), layers.end(), [z](float h){return std::abs(z-h)<.64f;})) continue;
        if (std::any_of(col.points.begin(),col.points.end(),[z,free_height](Hit h){return std::abs(z-h.z)<free_height;})) continue;
        layers.push_back(z);
      }
    }
    for (float z: layers) {
      const bool inferred=!std::isfinite(close_height(col,z));
      int supported=0, flat=0;
      float dx=0,dy=0;
      for (int i=-1;i<=1;++i) for (int j=-1;j<=1;++j) {
        float d=std::abs(close_height(at(x+i,y+j),z)-z);
        if (!std::isfinite(d)) continue;
        ++supported;
        if (d<.08) ++flat;
        if (!j) dx=std::max(d,dx);
        if (!i) dy=std::max(d,dy);
      }
      if (supported < (inferred?5:4) || flat<2) {
        // Sparse scans can have only one return per 20 cm. Require built-in
        // support in both axes before keeping a measured or one-cell gap.
        int n=0;
        bool l=false,r=false,u=false,d=false;
        for(int i=-2;i<=2;++i) for(int j=-2;j<=2;++j) {
          if(std::abs(close_height(at(x+i,y+j),z)-z)>.075f) continue;
          ++n; l|=i<0; r|=i>0; u|=j<0; d|=j>0;
        }
        if(n<6 || !l || !r || !u || !d) continue;
      }
      // PCT gradient/step cost with M20's cylindrical body exclusion and
      // continuous soft inflation in metres. All raw hits participate.
      const float grad=std::hypot(dx,dy);
      float cost=terrain_cost(dx,dy);
      float near2=.65f*.65f, headroom=preferred_height;
      // Preserve the full headroom on step edges. The flat envelope is
      // derived from the complete walking platform, never the COM alone.
      const float required=grad>stand ? preferred_height : free_height;
      for (int j=-5;j<=5;++j) for (int i=-5;i<=5;++i) {
        const auto& p=at(x+i,y+j).points;
        auto it=std::lower_bound(p.begin(),p.end(),z+.29f,[](Hit h, float v){return h.z<v;});
        for (;it!=p.end() && it->z<=z+preferred_height;++it) {
          float ax=it->x-x*res, ay=it->y-y*res;
          if (it->z>z+required) {
            if(ax*ax+ay*ay<=clearance*clearance) headroom=std::min(headroom,it->z-z);
            break;
          }
          near2=std::min(near2,ax*ax+ay*ay);
        }
      }
      if (near2<clearance*clearance) continue;
      const float inflation=40*(.65f-std::sqrt(near2))/(.65f-clearance);
      float penalty=.6f*(9-supported)+(inferred?5:0);
      // Soft cost below preferred headroom, in addition to hard exclusion.
      if (headroom<preferred_height)
        penalty+=20.f*(preferred_height-headroom)/(preferred_height-free_height);
      cost=std::min(48.f,std::max(cost,inflation)+penalty);
      const int id=nodes.size();
      check(id<2000000,"tomogram exceeds 2M surfaces");
      nodes.push_back({float(x),float(y),z,cost,0,z,std::min(48.f,inflation+penalty),
                       inferred?0.f:1.f,0,z,z,penalty,0,std::sqrt(near2),0});
      col.nodes.push_back(id);
      parent.push_back(id);
      for (auto adj : {&at(x-1,y), &at(x,y-1)})
        for (int j : adj->nodes)
          if (std::abs(double(z)-nodes[j].z)<=Astar::kMaxStep) {
            const int a=root(j), b=root(id);
            parent[std::max(a,b)]=std::min(a,b);
          }
    }
  }
  for (size_t i=0;i<nodes.size();++i) nodes[i].component=root(i);
  // A robust local plane intercept. Opposite samples cancel any linear
  // slope. A median rejects spurious maxima in individual PCD columns.
  // Require at least 20% of a 7x7 PCT kernel in matched pairs. Never
  // synthesize support, mix layers, or average a riser into the floor.
  constexpr int radius=3, pairs=24;
  for (auto& v:nodes) {
    const int x=int(v.x), y=int(v.y);
    // Repeated scans can produce two thin bands over a single floor.
    // Only select an actually observed lower return when a continuous
    // lower sheet exists on all four sides, other columns see BOTH
    // bands, and either some columns see only the lower one, or the
    // lower sheet is exceptionally dense and level. A real riser
    // normally has lower returns on only one side of its edge.
    auto lower=[](const Column& col,float top) {
      auto it=std::lower_bound(col.points.begin(),col.points.end(),top-.15f,
          [](Hit p,float z){return p.z<z;});
      return it!=col.points.end() && it->z<top-.05f ? it->z : float(INFINITY);
    };
    const float base=lower(at(x,y),v.z);
    if(std::isfinite(base)) {
      std::array<float,25> band;
      int m=0, mixed=0, single=0, tight=0;
      bool left=false,right=false,front=false,back=false;
      for(int i=-2;i<=2;++i) for(int j=-2;j<=2;++j) {
        const auto& col=at(x+i,y+j);
        for(int k:col.nodes) {
          const auto& u=nodes[k];
          if(u.component!=v.component || std::abs(u.z-v.z)>.16f) continue;
          const bool low=std::abs(u.z-base)<.032f;
          const float h=low ? u.z : lower(col,u.z);
          if(std::abs(h-base)>=.032f || !std::isfinite(close_height(col,u.z))) continue;
          band[m++]=h;
          tight+=std::abs(h-base)<.015f;
          if(low) ++single; else ++mixed;
          left|=i<0; right|=i>0; front|=j>0; back|=j<0;
          break;
        }
      }
      if(m>=14 && (single>=4 || tight>=20) && mixed>=4 && left && right && front && back) {
        std::sort(band.begin(),band.begin()+m);
        v.reference_z=band[m/2];
        continue;
      }
    }
    auto sample=[&](int i,int j) {
      const auto& col=at(x+i,y+j);
      for(int k:col.nodes) {
        const auto& u=nodes[k];
        if(u.component==v.component && std::abs(u.z-v.z)<=stand &&
           std::isfinite(close_height(col,u.z))) return u.z;
      }
      return float(INFINITY);
    };
    std::array<float,pairs> h;
    int n=0;
    bool edge=false;
    for(int i=0;i<=radius;++i) for(int j=i ? -radius : 1;j<=radius;++j) {
      if(i<=1 && std::abs(j)<=1) {
        for(int sign:{1,-1}) {
          float z=close_height(at(x+sign*i,y+sign*j),v.z);
          if(std::isfinite(z) && std::abs(z-v.z)>stand) edge=true;
        }
      }
      const float a=sample(i,j), b=sample(-i,-j);
      if(std::isfinite(a+b)) h[n++]=.5f*(a+b);
    }
    if(edge || n<.20f*pairs) continue;
    std::sort(h.begin(),h.begin()+n);
    v.reference_z=.5f*(h[(n-1)/2]+h[n/2]);
  }
  // The patch pass needs only the sparse layers and the point columns.
  auto column=[&](int x, int y) -> const Column* {
    return x>=x0 && x<=x1 && y>=y0 && y<=y1 ? &at(x,y) : nullptr;
  };
  build_level_patches(nodes,column);
  build_search_costs(nodes,column,close_height,clearance);
  fwrite(nodes.data(),sizeof(Surface),nodes.size(),stdout);
}

void search(size_t n, size_t k, bool refine, float turn_radius=0) {
  check(n>0 && n<=2000000 && k<=128 && k>=2,"invalid graph dimensions");
  const auto s=read_array<Surface>(n);
  const auto queries=read_array<uint32_t>(k);
  int x0=1000000,x1=-x0,y0=x0,y1=-x0,depth=0,run=0;
  for (size_t i=0;i<n;++i) {
    const auto& p=s[i];
    check(std::abs(p.x)<100000 && std::abs(p.y)<100000 && std::abs(p.z)<10000 &&
          p.cost>=0 && p.cost<50, "invalid tomogram");
    x0=std::min(x0,int(p.x)); y0=std::min(y0,int(p.y));
    x1=std::max(x1,int(p.x)); y1=std::max(y1,int(p.y));
    run=(i && s[i-1].x==p.x && s[i-1].y==p.y) ? run+1 : 1;
    depth=std::max(depth,run);
  }
  const int nx=x1-x0+1,ny=y1-y0+1;
  check(1LL*nx*ny*depth<=3800000, "tomogram exceeds memory budget");
  Eigen::MatrixXd cost=Eigen::MatrixXd::Constant(ny*depth,nx,50.);
  Eigen::MatrixXd height=Eigen::MatrixXd::Zero(ny*depth,nx);
  Eigen::MatrixXd reference=height;
  Eigen::MatrixXd distance_z=height;
  std::vector<Eigen::Vector3i> cells(n);
  int l=0;
  for (size_t i=0;i<n;++i) {
    const int x=int(s[i].x)-x0, y=int(s[i].y)-y0;
    l=(i && s[i-1].x==s[i].x && s[i-1].y==s[i].y) ? l+1 : 0;
    cells[i]=Eigen::Vector3i(l,x,y);
    cost(l*ny+y,x)=s[i].cost;
    height(l*ny+y,x)=s[i].z;
    reference(l*ny+y,x)=s[i].reference_z;
    distance_z(l*ny+y,x)=turn_radius>0 ? s[i].search_z : s[i].reference_z;
  }
  Astar planner;
  planner.Init(49.,depth,res,.085,cost,height,distance_z,refine);
  for (uint32_t i:queries) check(i<n,"invalid endpoint");
  for (size_t j=1;j<queries.size();++j) {
    if (!planner.Search(cells[queries[j-1]],cells[queries[j]],turn_radius)) {
      std::cout << "BLOCKED " << j << '\n';
      return;
    }
    const auto path=planner.GetResultMatrix();
    std::cout<<path.rows()<<'\n';
    for (int i=0;i<path.rows();++i) {
      const int layer=path(i,0), y=path(i,1), x=path(i,2);
      std::cout<< x+x0 <<' '<< y+y0 <<' '<<height(layer*ny+y,x)<<' '<<reference(layer*ny+y,x)<<'\n';
    }
  }
}
}
int main(int argc,char**argv) try {
  check(argc>=2,"missing PCT operation");
  if (std::string(argv[1])=="build-v7" && argc==5)
    build(std::stoull(argv[2]),std::stof(argv[3]),std::stof(argv[4]));
  else if (argc==5 && std::string(argv[1])=="directed-v2") {
    const float turn_radius=std::stof(argv[4]);
    check(turn_radius>0 && turn_radius<=1,"invalid turn radius");
    search(std::stoull(argv[2]),std::stoull(argv[3]),true,turn_radius);
  }
  else if (argc==4 && (std::string(argv[1])=="search-v6" || std::string(argv[1])=="refine-v4"))
    search(std::stoull(argv[2]),std::stoull(argv[3]),std::string(argv[1])=="refine-v4");
  else throw std::runtime_error("unknown PCT operation");
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
