// SPDX-License-Identifier: GPL-2.0-or-later
// Static segmentation on the sparse multi-height PCT graph. This is an
// annotation of existing nodes only. No edges, ranges or costs change here.
template<class Lookup>
void build_level_patches(std::vector<Surface>& nodes, Lookup column) {
  const int n = int(nodes.size());
  std::vector<float> local(n, INFINITY);
  std::vector<unsigned char> seed(n), seen(n);
  auto near = [&](int id, int dx, int dy) {
    const auto& p = nodes[id];
    const Column* c = column(int(p.x)+dx, int(p.y)+dy);
    if (c) for (int j : c->nodes) {
      if (nodes[j].component==p.component &&
          std::abs(nodes[j].reference_z-p.reference_z)<=.16f) return j;
    }
    return -1;
  };
  // One vote per measured column. Count returns on the lower sheet only
  // when there is actual evidence in this column and across the footprint.
  for (int i=0;i<n;++i) {
    auto& p = nodes[i];
    p.floor_z = p.reference_z;
    std::array<float,29> h;
    int count=0;
    for (int dy=-3;dy<=3;++dy) for (int dx=-3;dx<=3;++dx) {
      if (dx*dx+dy*dy>9) continue;
      const int j = near(i,dx,dy);
      if (j>=0 && nodes[j].observed) h[count++]=nodes[j].reference_z;
    }
    if (count<6) continue;
    std::nth_element(h.begin(),h.begin()+count/2,h.begin()+count);
    const float median=h[count/2];
    if (std::abs(median-p.reference_z)>.035f) {
      // A single high return does not prove that there is ground under it.
      if (p.reference_z<median || p.z-median>.15f) continue;
      const auto& hits=column(int(p.x),int(p.y))->points;
      const auto it=std::lower_bound(hits.begin(),hits.end(),median-.02f,
                                      [](Hit a,float z){return a.z<z;});
      if (it==hits.end() || it->z>median+.02f) continue;
      int agree=0;
      for (int k=0;k<count;++k) agree += std::abs(h[k]-median)<.025f;
      if (agree*3<2*count) continue;
    }
    local[i]=median;
  }
  // A flat seed must be supported in two independent horizontal directions.
  // Fit z = ax + by + c to footprint medians over a ~2 m window. Centering
  // the normal equations avoids dependence on the map origin.
  for (int i=0;i<n;++i) {
    if (!std::isfinite(local[i]) || !nodes[i].observed) continue;
    double x=0,y=0,z=0,xx=0,yy=0,zz=0,xy=0,xz=0,yz=0,m=0;
    int observed=0;
    for (int dy=-8;dy<=8;dy+=2) for (int dx=-8;dx<=8;dx+=2) {
      const int j=near(i,dx,dy);
      if (j<0 || !nodes[j].observed || !std::isfinite(local[j])) continue;
      const double u=dx*res,v=dy*res,w=local[j]-local[i];
      ++observed;
      // Fit the dominant band, not a slope between two groups of returns.
      if (std::abs(w)>res/2) continue;
      ++m; x+=u; y+=v; z+=w;
      xx+=u*u; yy+=v*v; zz+=w*w; xy+=u*v; xz+=u*w; yz+=v*w;
    }
    if (m<10 || m<.8*observed) continue;
    xx-=x*x/m; yy-=y*y/m; xy-=x*y/m;
    zz-=z*z/m; xz-=x*z/m; yz-=y*z/m;
    const double det=xx*yy-xy*xy;
    if (det<=.005*m*(xx+yy)) continue;
    const double a=(yy*xz-xy*yz)/det, b=(xx*yz-xy*xz)/det;
    seed[i] = a*a+b*b<=.025*.025 && zz-a*xz-b*yz<=m*.018*.018;
  }
  // Do not use the global reachability id as a floor id: the two ends of
  // a staircase can belong to the very same connected component.
  auto adjacent = [&](int i, auto visit) {
    for (auto d : {std::pair<int,int>{-1,0},{1,0},{0,-1},{0,1}}) {
      const int j=near(i,d.first,d.second);
      if (j>=0 && std::abs(local[i]-local[j])<=.025f) visit(j);
    }
  };
  std::vector<int> region,frontier;
  std::vector<float> heights;
  for (int i=0;i<n;++i) {
    if (!seed[i] || seen[i]) continue;
    region.clear(); region.push_back(i); seen[i]=1;
    heights.clear();
    for (size_t k=0;k<region.size();++k) {
      const int u=region[k];
      heights.push_back(local[u]);
      adjacent(u,[&](int j) {
        if (seed[j] && !seen[j]) { seen[j]=1; region.push_back(j); }
      });
    }
    // At least a square metre of reliable evidence, larger than a tread.
    if (heights.size()*res*res<1.) continue;
    std::sort(heights.begin(),heights.end());
    // Maximum consensus under the half-cell residual bound. Among equally
    // large sets, minimize the absolute error to all measured seed heights.
    const float median=heights[heights.size()/2];
    size_t best=0, left=0;
    float floor=median;
    for (size_t right=0;right<heights.size();++right) {
      while (heights[right]-res/2>heights[left]+res/2) ++left;
      const size_t size=right-left+1;
      const float z=std::clamp(median,heights[right]-res/2,heights[left]+res/2);
      if (size>best || (size==best && std::abs(z-median)<std::abs(floor-median))) {
        best=size; floor=z;
      }
    }
    // Use the *magnitude* of the residual beyond the half-cell bound.
    // Many returns barely outside the bound need not veto a good core.
    // An extended incline has no dominant horizontal core.
    if (best*2<=heights.size() || best*res*res<1.) continue;
    double excess=0.;
    for (float z : heights) {
      const double e=std::max(0.f,std::abs(z-floor)-res/2);
      excess+=e*e;
    }
    if (excess>heights.size()*.018*.018) continue;
    for (int j : region) {
      auto& p=nodes[j];
      if (std::abs(local[j]-floor)>res/2 || std::abs(p.z-floor)>.15f) continue;
      p.patch=float(i+1); p.floor_z=floor;
      frontier.push_back(j);
    }
  }
  // Recover boundaries where a regression window was incomplete. Limit
  // growth to a body half-width, never propagate through a step or a gap.
  size_t begin=0;
  for (int layer=0;layer<2;++layer) {
    const size_t end=frontier.size();
    for (;begin<end;++begin) {
      const int i=frontier[begin];
      adjacent(i,[&](int j) {
        auto& p=nodes[j];
        if (p.patch || std::abs(local[j]-nodes[i].floor_z)>res/2 ||
            std::abs(p.z-nodes[i].floor_z)>.15f) return;
        p.patch=nodes[i].patch;
        p.floor_z=nodes[i].floor_z;
        frontier.push_back(j);
      });
    }
  }
}
