// SPDX-License-Identifier: GPL-2.0-or-later
// PCT_planner 35cd73f, Bowen Yang and Jie Cheng. See ../NOTICE.
// M20 changes (2026-12-30): packed tomograms, measured gateway heights,
// diagonal clearance, repeatable searches and immutable heap entries.
#include "a_star/a_star_search.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <queue>
#include <stdexcept>
#include <unordered_map>

// Eight neighbors in XY
static std::vector<Eigen::Vector2i> kNeighbors = std::vector<Eigen::Vector2i>{
    Eigen::Vector2i(-1, -1), Eigen::Vector2i(-1, 0), Eigen::Vector2i(-1, 1),
    Eigen::Vector2i(0, -1),  Eigen::Vector2i(0, 1),  Eigen::Vector2i(1, -1),
    Eigen::Vector2i(1, 0),   Eigen::Vector2i(1, 1),
};

void Astar::Init(const double cost_threshold, const int num_layers,
                 const double resolution,  const double step_cost_weight, const Eigen::MatrixXd& cost_map,
                 const Eigen::MatrixXd& height_map,
                 const Eigen::MatrixXd& ele_map, bool use_reference) {
  resolution_ = resolution;
  cost_threshold_ = cost_threshold;
  step_cost_weight_ = step_cost_weight;

  max_x_ = cost_map.cols();
  max_y_ = cost_map.rows() / num_layers;
  max_layers_ = num_layers;
  xy_size_ = max_x_ * max_y_;

  int row_offset = 0;
  grid_map_.resize(max_layers_);
  for (int i = 0; i < max_layers_; ++i) {
    row_offset = i * max_y_;
    grid_map_[i].resize(max_y_);
    for (int j = 0; j < max_y_; ++j) {
      grid_map_[i][j].resize(max_x_);
      for (int k = 0; k < max_x_; ++k) {
        double height = height_map(j + row_offset, k);
        // Only distance and heuristic use the fitted plane on a repeat
        // search. DecideLayer always checks the measured support heights.
        int z = std::lround((use_reference ? ele_map(j+row_offset,k) : height) / resolution);
        grid_map_[i][j][k] = Node(Eigen::Vector3i(z, j, k), nullptr);
        grid_map_[i][j][k].cost = cost_map(j + row_offset, k);
        grid_map_[i][j][k].height = height;
        grid_map_[i][j][k].ele = ele_map(j + row_offset, k);
        grid_map_[i][j][k].layer = i;
      }
    }
  }
}

void Astar::Reset() {
  for (size_t i = 0; i < grid_map_.size(); ++i) {
    for (size_t j = 0; j < grid_map_[i].size(); ++j) {
      for (size_t k = 0; k < grid_map_[i][j].size(); ++k) {
        grid_map_[i][j][k].Reset();
      }
    }
  }
}

bool Astar::Search(const Eigen::Vector3i& start, const Eigen::Vector3i& goal, double turn_radius_m) {
  Reset();
  search_result_.clear();
  auto start_node = &grid_map_[start[0]][start[2]][start[1]];
  auto goal_node = &grid_map_[goal[0]][goal[2]][goal[1]];
  if (start_node->cost > cost_threshold_ || goal_node->cost > cost_threshold_) return false;
  start_node->g = start_node->f = 0;
  struct Entry {
    double f;
    Node* node;
    bool operator<(const Entry& b) const { return f > b.f; }
  };
  std::priority_queue<Entry> open_set;
  // When a turn has a price, arriving at the same cell facing two
  // different directions is NOT the same state. Keep the dense base grid
  // for collision queries and allocate heading labels only as needed.
  std::unordered_map<Node*,std::array<Node*,8>> arrivals;
  std::deque<Node> labels;
  const bool directed = turn_radius_m>0.;
  open_set.push({0, start_node});
  while (!open_set.empty()) {
    const auto best = open_set.top();
    open_set.pop();
    Node* current_node = best.node;
    if (current_node->f != best.f) continue;
    if (current_node == goal_node || (directed && current_node->layer==goal[0] &&
        current_node->idx[1]==goal[2] && current_node->idx[2]==goal[1])) {
      while (current_node != nullptr) {
        search_result_.emplace_back(current_node->layer,current_node->idx[1],current_node->idx[2]);
        current_node = current_node->parent;
      }
      std::reverse(search_result_.begin(), search_result_.end());
      return true;
    }
    int i, j = 0;
    double tentative_g = 0.0;
    for (size_t dir=0;dir<kNeighbors.size();++dir) {
      const auto& neighbor=kNeighbors[dir];
      i = current_node->idx[1] + neighbor[0];
      j = current_node->idx[2] + neighbor[1];

      if (i < 0 || i >= max_y_ || j < 0 || j >= max_x_) {
        continue;
      }

      int layer = DecideLayer(current_node, i, j);
      if (layer < 0) continue;
      auto neighbor_node = &grid_map_[layer][i][j];
      if (neighbor[0] && neighbor[1]) {
        // No cuts across a diagonal when either intermediate cell is blocked.
        const int r = current_node->idx[1], col = current_node->idx[2];
        if (DecideLayer(current_node, r, j) < 0 || DecideLayer(current_node, i, col) < 0 ||
            DecideLayer(neighbor_node, r, j) < 0 || DecideLayer(neighbor_node, i, col) < 0) continue;
      }

      auto diff = neighbor_node->idx - current_node->idx;
      double step_cost = step_cost_weight_ * neighbor_node->cost;

      // Preserve the legacy search as the single-variable control. For
      // the directional search, use continuous reference heights. A tiny
      // change across a rounding boundary must not cost an entire cell.
      const double dz = directed ? (neighbor_node->ele-current_node->ele)/resolution_ : diff[0];
      tentative_g = current_node->g + std::sqrt(dz*dz + diff[1]*diff[1] + diff[2]*diff[2]) + step_cost;
      if (directed) {
        // Ordinary cell costs are softened on the desktop. Price a large
        // measured transition separately, even on a fitted plane. At the
        // largest permissible step prefer a detour of up to one body width.
        const double rise = std::abs(neighbor_node->height-current_node->height);
        const double excess = std::max(0., rise-kLowRise)/(kMaxStep-kLowRise);
        tentative_g += turn_radius_m*excess/resolution_;
        if (current_node->parent) {
          const int dy=current_node->idx[1]-current_node->parent->idx[1];
          const int dx=current_node->idx[2]-current_node->parent->idx[2];
          const double turn=std::atan2(std::abs(dx*diff[1]-dy*diff[2]),dx*diff[2]+dy*diff[1]);
          tentative_g+=turn_radius_m*turn/resolution_;
        }
        Node*& label=arrivals[neighbor_node][dir];
        if (!label) {
          if (labels.size()>=1000000) throw std::runtime_error("directional search memory budget");
          labels.push_back(*neighbor_node);
          label=&labels.back();
        }
        neighbor_node=label;
      }

      if (tentative_g < neighbor_node->g) {
        neighbor_node->g = tentative_g;
        // XY octile distance is a lower bound even across steps and ramps.
        const int dx=std::abs(goal[1]-j),dy=std::abs(goal[2]-i);
        const double h=directed ? std::max(dx,dy)+(std::sqrt(2.)-1.)*std::min(dx,dy) :
                                  GetHeuristic(neighbor_node,goal_node);
        neighbor_node->f = tentative_g + h;
        neighbor_node->parent = current_node;
        open_set.push({neighbor_node->f, neighbor_node});
      }
    }
  }

  return false;
}

// Identical surfaces from overlapping slices are collapsed column by
// column. Layer indices are local: only an actual step is a gateway.
int Astar::DecideLayer(const Node* from, int row, int col) const {
  for (int layer = 0; layer < max_layers_; ++layer) {
    const Node& next = grid_map_[layer][row][col];
    if (next.cost <= cost_threshold_ && std::abs(next.height - from->height) <= kMaxStep)
      return layer;
  }
  return -1;
}

double Astar::GetHeuristic(const Node* node1, const Node* node2) const {
  double cost = 0.0;

  if (h_type_ == kEuclidean) {
    // l2 distance
    cost = (node1->idx - node2->idx).cast<double>().norm();
  } else if (h_type_ == kDiagonal) {
    // octile distance
    Eigen::Vector3i d = node1->idx - node2->idx;
    int dx = abs(d(0)), dy = abs(d(1)), dz = abs(d(2));
    int dmin = std::min(dx, std::min(dy, dz));
    int dmax = std::max(dx, std::max(dy, dz));
    int dmid = dx + dy + dz - dmin - dmax;
    double h =
        std::sqrt(3) * dmin + std::sqrt(2) * (dmid - dmin) + (dmax - dmid);
    cost = h;
  } else if (h_type_ == kManhattan) {
    cost = (node1->idx - node2->idx).lpNorm<1>();
  } else {
    assert(false && "not implemented");
  }


  return cost;
}

Eigen::MatrixXd Astar::GetResultMatrix() const {
  if (search_result_.empty()) {

    return Eigen::MatrixXd();
  }

  Eigen::MatrixXd path_matrix(search_result_.size(), 3);
  for (size_t i = 0; i < search_result_.size(); ++i) {
    path_matrix.row(i) = search_result_[i].cast<double>().transpose();
  }
  return path_matrix;
}
