// SPDX-License-Identifier: GPL-2.0-or-later
// Offline, process-isolated adapter for PCT_planner 35cd73f.
#include "a_star/a_star_search.h"
#include "trajectory_optimization/gpmp_optimizer/gpmp_optimizer.h"
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace {
template<class T> T read_value() {
  T x;
  if (!std::cin.read(reinterpret_cast<char*>(&x), sizeof x))
    throw std::runtime_error("incomplete request");
  return x;
}
void require(bool v) {
  if (!v) throw std::runtime_error("invalid data or solution");
}
}

int main(int argc, char** argv) try {
  if (argc != 2) return 1;
  if (std::string(argv[1]) == "--version") {
    std::cout << "PCT 35cd73f / GPMP / OSQP v1\n";
    return 0;
  }
  const int rows=read_value<int32_t>(), cols=read_value<int32_t>();
  const int depth=read_value<int32_t>(), n=read_value<int32_t>();
  const double resolution=read_value<double>();
  require(rows>1 && cols>1 && depth>0 && depth<=512 && 1LL*rows*cols<=2000000/depth);
  require(resolution>=.05 && resolution<=.25 && n>=0 && n<=2048);
  using Matrix = Eigen::MatrixXd;
  auto matrix = [&]() -> Matrix {
    // Horizontal axes here are (column, row). The Python adapter packs rows.
    Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> a(depth*rows, cols);
    require(bool(std::cin.read(reinterpret_cast<char*>(a.data()), a.size()*sizeof(float))));
    require(a.allFinite());
    return a.cast<double>();
  };
  auto cost=matrix(), height=matrix();
  std::ofstream out(argv[1]);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.precision(12);
  if (!n) {
    auto gateway=matrix();
    auto endpoint=[&](){
      const int l=read_value<int32_t>(), x=read_value<int32_t>(), y=read_value<int32_t>();
      require(l>=0 && l<depth && x>=0 && x<cols && y>=0 && y<rows);
      return Eigen::Vector3i(l,x,y);
    };
    const auto a=endpoint(), b=endpoint();
    Astar astar;
    astar.Init(20,depth,resolution,.2,cost,height,gateway);
    if (!astar.Search(a,b)) return 2;
    for(const auto& p:astar.GetPathPoints()) out<<p.x<<' '<<p.y<<' '<<p.height<<'\n';
  } else {
    require(n>=3 && depth==1);
    auto ceil=matrix();
    const auto zeros=Matrix::Zero(rows,cols);
    auto grid=std::make_shared<DenseElevationMap>();
    // Upstream GetValueBilinearSafe differentiates the cost grid internally.
    grid->Init(resolution,1,cost,zeros,height,ceil,zeros,zeros);
    std::vector<PathPoint> path(n);
    for(int i=0;i<n;++i) {
      auto& p=path[i];
      p.x=read_value<double>(); p.y=read_value<double>(); p.height=read_value<double>();
      require(p.x>=0 && p.x<cols && p.y>=0 && p.y<rows && std::isfinite(p.height));
      if(i) p.heading=std::atan2(p.y-path[i-1].y,p.x-path[i-1].x);
    }
    path.front().heading=path[1].heading;
    path.front().ref_v=path.back().ref_v=1;
    GPMPOptimizer solver(15.,10.,grid);
    solver.SetReferenceHeight(0.);
    require(solver.GenerateTrajectory(path,200));
    auto traj=solver.GetResultMatrix();
    auto h=solver.GetResultHeight();
    require(traj.rows()==h.size() && traj.allFinite() && h.allFinite());
    for(int i=0;i<traj.rows();++i)
      out<<traj(i,0)<<' '<<traj(i,3)<<' '<<h(i)<<'\n';
  }
  out.close();
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 3;
}
