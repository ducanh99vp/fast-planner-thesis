/**
* This file is part of Fast-Planner.
*
* Copyright 2019 Boyu Zhou, Aerial Robotics Group, Hong Kong University of Science and Technology, <uav.ust.hk>
* Developed by Boyu Zhou <bzhouai at connect dot ust dot hk>, <uv dot boyuzhou at gmail dot com>
* for more information see <https://github.com/HKUST-Aerial-Robotics/Fast-Planner>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* Fast-Planner is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* Fast-Planner is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with Fast-Planner. If not, see <http://www.gnu.org/licenses/>.
*/



#ifndef _ASTAR_H
#define _ASTAR_H

#include <Eigen/Eigen>
#include <iostream>
#include <map>
#include <ros/console.h>
#include <ros/ros.h>
#include <string>
#include <unordered_map>
// #include "grad_spline/sdf_map.h"
#include "plan_env/edt_environment.h"
#include <boost/functional/hash.hpp>
#include <queue>
namespace fast_planner {
// #define REACH_HORIZON 1
// #define REACH_END 2
// #define NO_PATH 3
#define IN_CLOSE_SET 'a'
#define IN_OPEN_SET 'b'
#define NOT_EXPAND 'c'
#define inf 1 >> 30

class Node {
public:
  /* -------------------- */
  Eigen::Vector3i index;
  Eigen::Vector3d position;
  double g_score, f_score;
  Node* parent;
  char node_state;

  double time;  // dyn
  int time_idx;

  /* -------------------- */
  Node() {
    parent = NULL;
    node_state = NOT_EXPAND;
  }
  ~Node(){};
};
typedef Node* NodePtr;

class NodeComparator0 {
public:
  bool operator()(NodePtr node1, NodePtr node2) {
    return node1->f_score > node2->f_score;
  }
};

template <typename T>
struct matrix_hash0 : std::unary_function<T, size_t> {
  std::size_t operator()(T const& matrix) const {
    size_t seed = 0;
    for (size_t i = 0; i < matrix.size(); ++i) {
      auto elem = *(matrix.data() + i);
      seed ^= std::hash<typename T::Scalar>()(elem) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }
    return seed;
  }
};

class NodeHashTable0 {
private:
  /* data */
  std::unordered_map<Eigen::Vector3i, NodePtr, matrix_hash0<Eigen::Vector3i>> data_3d_;
  std::unordered_map<Eigen::Vector4i, NodePtr, matrix_hash0<Eigen::Vector4i>> data_4d_;

public:
  NodeHashTable0(/* args */) {
  }
  ~NodeHashTable0() {
  }
  void insert(Eigen::Vector3i idx, NodePtr node) {
    data_3d_.insert(make_pair(idx, node));
  }
  void insert(Eigen::Vector3i idx, int time_idx, NodePtr node) {
    data_4d_.insert(make_pair(Eigen::Vector4i(idx(0), idx(1), idx(2), time_idx), node));
  }

  NodePtr find(Eigen::Vector3i idx) {
    auto iter = data_3d_.find(idx);
    return iter == data_3d_.end() ? NULL : iter->second;
  }
  NodePtr find(Eigen::Vector3i idx, int time_idx) {
    auto iter = data_4d_.find(Eigen::Vector4i(idx(0), idx(1), idx(2), time_idx));
    return iter == data_4d_.end() ? NULL : iter->second;
  }

  void clear() {
    data_3d_.clear();
    data_4d_.clear();
  }
};

class Astar {
private:
  /* ---------- main data structure ---------- */
  vector<NodePtr> path_node_pool_;
  int use_node_num_, iter_num_;
  NodeHashTable0 expanded_nodes_;
  std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator0> open_set_;
  std::vector<NodePtr> path_nodes_;

  /* ---------- record data ---------- */
  EDTEnvironment::Ptr edt_environment_;
  bool has_path_ = false;

  /* ---------- parameter ---------- */
  /* search */
  double lambda_heu_;
  double margin_;
  bool use_occ_;        // [CD1] kiem va cham tren luoi chiem dung (co tri nho) thay vi ESDF cuc bo
  double clearance_;    // [CD1] khoang ho toi o chiem dung khi use_occ_
  bool ignore_dyn_ = false;   // [CD2 21/10] o CHI do vet quet vat can dong coi la trong (duong toan cuc chi theo vat can tinh)
  double z_min_, z_max_;   // [CD1] dai do cao duoc phep cua duong toan cuc
  double z_weight_;        // [CD1] he so chi phi buoc theo phuong dung (>= 1)
  double soft_clearance_, soft_weight_;     // [CD1] o gan tuong hon soft_clearance_ thi buoc dat gap (1 + soft_weight_)
  /* [CD2 P3L] Chi phi MEM theo du doan vat can dong (P3): o ma UAV toi luc t_arr ~ |p - xuat phat| / dyn_soft_v_
     va vat can du doan (trong cua so t_arr +- 1 s) cach duoi dyn_soft_r_ thi buoc dat gap (1 + dyn_soft_w_).
     Chi xet t_arr <= dyn_soft_tmax_. Duong toan cuc vi vay chon LAN TRONG. 0 = tat. */
  double dyn_soft_w_ = 0.0, dyn_soft_r_ = 0.5, dyn_soft_v_ = 1.0, dyn_soft_tmax_ = 3.0, t_base_ = 0.0;
  Eigen::Vector3d s_start_;
 public:
  int n_dyn_pen_ = 0;   // [CD2 P3L] so buoc bi phat o lan tim gan nhat (chan doan)
  /* [M7 02/12] Gioi han thoi gian tim (giay, <= 0 = tat, nhu cu). A* dong hoc da co gioi han tu CD2 13/10
     (search/max_search_time); A* toan cuc thi chua: 3 UAV chung CPU -> co lan 0,6-1,0 s -> ke hoach phat tre
     0,44-0,81 s so voi moc -> traj_server nhay vao giua quy dao -> nghieng 39-137 do. */
  double max_search_time_ = -1.0;
 private:
  bool occFree(const Eigen::Vector3d& p, double r);   // [CD1]
  int allocate_num_;
  double tie_breaker_;
  /* map */
  double resolution_, inv_resolution_, time_resolution_, inv_time_resolution_;
  Eigen::Vector3d origin_, map_size_3d_;
  double time_origin_;

  /* helper */
  Eigen::Vector3i posToIndex(Eigen::Vector3d pt);
  int timeToIndex(double time);
  void retrievePath(NodePtr end_node);

  /* heuristic function */
  double getDiagHeu(Eigen::Vector3d x1, Eigen::Vector3d x2);
  double getManhHeu(Eigen::Vector3d x1, Eigen::Vector3d x2);
  double getEuclHeu(Eigen::Vector3d x1, Eigen::Vector3d x2);

public:
  Astar(){};
  ~Astar();

  enum { REACH_END = 1, NO_PATH = 2, TIMEOUT = 3 };   // [M7 02/12] TIMEOUT: qua astar/max_search_time

  /* main API */
  void setParam(ros::NodeHandle& nh);
  void init();
  bool pointFree(const Eigen::Vector3d& p) { return occFree(p, clearance_); }   // [CD1]
  void reset();
  void setTimeBase(double t_abs) { t_base_ = t_abs; }   // [CD2 P3L]
  int search(Eigen::Vector3d start_pt, Eigen::Vector3d end_pt, bool dynamic = false,
             double time_start = -1.0);

  void setEnvironment(const EDTEnvironment::Ptr& env);
  std::vector<Eigen::Vector3d> getPath();
  std::vector<NodePtr> getVisitedNodes();

  typedef shared_ptr<Astar> Ptr;
};

}  // namespace fast_planner

#endif