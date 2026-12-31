// SPDX-License-Identifier: GPL-2.0-or-later
// PCT_planner 35cd73f, Bowen Yang and Jie Cheng. See ../NOTICE.
// M20 changes (2026-12-30): packed tomograms, measured gateway heights,
// diagonal clearance, repeatable searches and immutable heap entries.
#pragma once

#include <Eigen/Core>
#include <vector>


enum HeuristicType : int { kEuclidean = 0, kManhattan = 1, kDiagonal = 2 };

class Node {
 public:
  Node() = default;
  Node(Eigen::Vector3i idx, Node* parent) : idx(idx), parent(parent) {}
  ~Node() = default;

  bool operator==(const Node& other) const { return idx == other.idx; }

  void Reset() {
    f = 0.0;
    g = 1e9;
    parent = nullptr;
  }

  double f = 1e9;
  double g = 1e9;
  double height = 0.0;
  double ele = 0;
  double cost = 0.0;
  int layer = 0;
  Eigen::Vector3i idx = Eigen::Vector3i(0, 0, 0);  // layer, row, col
  Node* parent = nullptr;
};

using MultiLayerGridMap = std::vector<std::vector<std::vector<Node>>>;

class Astar {
 public:
  static constexpr double kLowRise = .12;
  static constexpr double kMaxStep = .225;

  Astar(const HeuristicType h_type = kDiagonal) : h_type_(h_type) {
  }
  ~Astar() = default;

  void Init(const double cost_threshold, const int num_layers,
            const double resolution, const double step_cost_weight,  const Eigen::MatrixXd& cost_map,
            const Eigen::MatrixXd& height_map, const Eigen::MatrixXd& ele_map,
            bool use_reference=false);

  void Reset();

  bool Search(const Eigen::Vector3i& start, const Eigen::Vector3i& goal,
              double turn_radius_m = 0.);


  Eigen::MatrixXd GetResultMatrix() const;

 private:
  int DecideLayer(const Node* from, int row, int col) const;

  double GetHeuristic(const Node* node1, const Node* node2) const;

  HeuristicType h_type_ = kDiagonal;

  int max_x_ = 0;
  int max_y_ = 0;
  int max_layers_ = 0;
  int xy_size_ = 0;
  double resolution_ = 0;
  MultiLayerGridMap grid_map_;
  double cost_threshold_ = 35;
  double step_cost_weight_ = 1.0;

  std::vector<Eigen::Vector3i> search_result_;
};
