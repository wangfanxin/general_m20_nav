// SPDX-License-Identifier: GPL-2.0-or-later
// A cost exemption is not a new surface, a new graph edge or a gait command.
constexpr float low_rise=Astar::kLowRise, ring_tolerance=.025f;

float terrain_cost(float dx,float dy) {
  const float grad=std::hypot(dx,dy);
  return grad<=stand ? 15*grad*grad/(stand*stand) :
         15+5*std::max(dx,dy)*std::max(dx,dy)/(step*step);
}

template<class Lookup, class Height>
void build_search_costs(std::vector<Surface>& nodes, Lookup column, Height height,
                        float half_width) {
  auto adjacent=[&](const Surface& p,int dx,int dy) {
    auto c=column(int(p.x)+dx,int(p.y)+dy);
    if (c) for (int j:c->nodes) {
      if (nodes[j].component==p.component && std::abs(nodes[j].z-p.z)<=step) return j;
    }
    return -1;
  };
  // Do not start with the fitted map Z: a small solid ledge can have
  // its own level, and a high outlier is not evidence of a low obstacle.
  for (auto& p:nodes) {
    if (p.patch && std::abs(p.z-p.reference_z)<=low_rise+1e-6f)
      p.search_z=p.floor_z;
  }
  // Flood from a measured low neighbour. An island must be surrounded
  // by a complete ring on ONE plane, have a bounded height relative to
  // that ring (not to the last cell) and fit inside one body width.
  const int side=int(std::floor(2*half_width/res));
  std::vector<int> group;
  std::vector<float> ring;
  for (int i=0;i<int(nodes.size());++i) {
    const auto& first=nodes[i];
    if (!first.observed || first.bump) continue;
    int foot=-1;
    for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y) {
      const int j=adjacent(first,x,y);
      if (j>=0 && nodes[j].patch && nodes[j].observed &&
          (foot<0 || nodes[j].z<nodes[foot].z)) foot=j;
    }
    if (foot<0) continue;
    const float base=nodes[foot].z;
    if (first.z-base<=ring_tolerance || first.z-base>low_rise+ring_tolerance) continue;
    group.clear(); ring.clear(); group.push_back(i);
    float xmin=first.x,xmax=xmin,ymin=first.y,ymax=ymin,top=first.z;
    bool ok=true;
    for (size_t k=0;ok && k<group.size();++k) {
      const auto& p=nodes[group[k]];
      for (int x=-1;ok && x<=1;++x) for (int y=-1;y<=1;++y) {
        if (!x && !y) continue;
        const int j=adjacent(p,x,y);
        if (j<0 || !nodes[j].observed) { ok=false; break; }
        const auto& q=nodes[j];
        if (std::abs(q.z-base)<=ring_tolerance) {
          if (q.patch!=nodes[foot].patch) { ok=false; break; }
          ring.push_back(q.z);
          continue;
        }
        if (q.z<base || q.z-base>low_rise+ring_tolerance || q.bump) { ok=false; break; }
        xmin=std::min(xmin,q.x); xmax=std::max(xmax,q.x);
        ymin=std::min(ymin,q.y); ymax=std::max(ymax,q.y);
        if (xmax-xmin>=side || ymax-ymin>=side) { ok=false; break; }
        top=std::max(top,q.z);
        if (std::find(group.begin(),group.end(),j)==group.end()) group.push_back(j);
      }
    }
    if (!ok || ring.empty()) continue;
    std::sort(ring.begin(),ring.end());
    const float rise=top-ring[ring.size()/2];
    if (rise<=ring_tolerance || rise>low_rise+1e-6f) continue;
    for (int j:group) {
      nodes[j].search_z=nodes[foot].floor_z;
      nodes[j].bump=rise;
    }
  }
  // Recompute BOTH sides of affected transitions. Keep any unrelated
  // step at the same cell and the original cost of non-traversable edges.
  for (auto& p:nodes) {
    float dx=0,dy=0;
    for (auto d:{std::pair<int,int>{1,0},{-1,0},{0,1},{0,-1}}) {
      auto c=column(int(p.x)+d.first,int(p.y)+d.second);
      if (!c) continue;
      const float h=height(*c,p.z);
      if (!std::isfinite(h)) continue;
      float gap=std::abs(p.z-h);
      const int j=adjacent(p,d.first,d.second);
      if (j>=0 && nodes[j].z==h) {
        auto& q=nodes[j];
        if (p.bump || q.bump || (p.patch && p.patch==q.patch && gap<=low_rise+1e-6f))
          gap=std::min(gap,std::abs(p.search_z-q.search_z));
      }
      auto& axis=d.first?dx:dy;
      axis=std::max(axis,gap);
    }
    // search_cost held the sampling/headroom penalty during map assembly.
    const float penalty=p.search_cost;
    p.terrain=std::min(p.cost,terrain_cost(dx,dy)+penalty);
    p.search_cost=std::max(p.other_cost,p.terrain);
  }
}
