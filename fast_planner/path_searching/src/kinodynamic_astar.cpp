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

#include <path_searching/kinodynamic_astar.h>
#include <sstream>
#include <plan_env/sdf_map.h>

using namespace std;
using namespace Eigen;

namespace fast_planner
{
KinodynamicAstar::~KinodynamicAstar()
{
  for (int i = 0; i < allocate_num_; i++)
  {
    delete path_node_pool_[i];
  }
}

/* [CD2] Kiem chiem dung cho A*, co bong bong thoat quanh diem xuat phat.
 * Ban dau: chi bat khi diem xuat phat bi chiem -> giam that bai 623 -> 50 lan
 * tren 10 hat. 50 lan con lai deu co diem xuat phat CHUA bi chiem nhung chi cach
 * mep 0.1-0.3 m, buoc di dau tien lai cham vung cam.
 * Ban sau: trong bong bong, bo qua o CHI DO VET QUET (dyn_only), LUON LUON; o
 * vat can that (cot, tuong, san) KHONG BAO GIO duoc bo qua -> khong cat qua cot. */
bool KinodynamicAstar::occupiedForSearch(const Eigen::Vector3d& pos) {
  if (edt_environment_->sdf_map_->getInflateOccupancy(pos) != 1) return false;
  if (start_escape_ > 0.0 && (pos - search_start_).norm() < start_escape_ &&
      edt_environment_->sdf_map_->getDynOnly(pos) == 1)
    return false;
  return true;
}

/* [CD2 P3] Bong bong thoat: gan diem xuat phat (start_escape_) chi loai khi ben trong than vat can
   (d < 0), de UAV dang sat vat can van tim duoc buoc di ra. CHI bat khi diem xuat phat da nam trong
   bien dyn_margin_ (dyn_escape_): ban dau bat luon -> UAV dung cho cach hop 0.5 m duoc phep ve duong
   sat lan cua hop ngay doan dau -> cham (I4-R3 hat 1, 26/10).
   [26/10] d > 0 van qua de: xuat phat cach tru 0.29 m, duong ban toi dich cat ngang mui tru 0.11 m
   nam tron trong bong bong (I4-R2 hat 7). dyn_escape_floor_ > 0: khong cho lai gan hon
   min(khoang cach luc xuat phat, dyn_escape_floor_) — chi duoc di ra, khong duoc lai gan. */
bool KinodynamicAstar::dynHit(const Eigen::Vector3d& pos, double t_rel) {
  if (!dyn_time_ || t_rel > dyn_tmax_) return false;
  const double d = edt_environment_->sdf_map_->dynPredMinDist(pos, t_base_ + t_rel);
  if (d >= dyn_margin_) return false;
  const double d_floor = std::max(0.0, std::min(dyn_start_d_, dyn_escape_floor_));
  if (dyn_escape_ && (pos - search_start_).norm() < start_escape_ && d > d_floor) return false;
  return true;
}

/* [CD2 21/10] Vo boc: chay tim nhu cu, roi ghi log chan doan neu bat (moi duong return deu qua day). */
int KinodynamicAstar::search(Eigen::Vector3d start_pt, Eigen::Vector3d start_v, Eigen::Vector3d start_a,
                             Eigen::Vector3d end_pt, Eigen::Vector3d end_v, bool init, bool dynamic, double time_start)
{
  dbg_nodes_.clear();
  const int r = searchImpl(start_pt, start_v, start_a, end_pt, end_v, init, dynamic, time_start);
  if (!debug_dir_.empty()) dumpSearch(r, start_pt, start_v, start_a, end_pt, init);
  return r;
}

void KinodynamicAstar::dumpSearch(int ket_qua, const Eigen::Vector3d& sp, const Eigen::Vector3d& sv,
                                  const Eigen::Vector3d& sa, const Eigen::Vector3d& ep, bool init) {
  char ten[512];
  snprintf(ten, sizeof(ten), "%s/tim_%04d.txt", debug_dir_.c_str(), debug_count_++);
  FILE* f = fopen(ten, "w");
  if (!f) return;
  fprintf(f, "stamp %.4f\nket_qua %d\ninit %d\nescape %.3f %d\n", ros::Time::now().toSec(), ket_qua,
          int(init), start_escape_, int(escape_active_));
  fprintf(f, "start %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n", sp(0), sp(1), sp(2), sv(0), sv(1),
          sv(2), sa(0), sa(1), sa(2));
  fprintf(f, "goal %.4f %.4f %.4f\n", ep(0), ep(1), ep(2));
  const bool co_duong = (ket_qua == REACH_HORIZON || ket_qua == REACH_END || ket_qua == NEAR_END);
  fprintf(f, "path %d\n", co_duong ? int(path_nodes_.size()) : 0);
  if (co_duong)
    for (const auto& n : path_nodes_)
      fprintf(f, "%.3f %.3f %.3f %.3f %.3f %.3f\n", n->state(0), n->state(1), n->state(2), n->state(3),
              n->state(4), n->state(5));
  fprintf(f, "nodes %d\n", int(dbg_nodes_.size()));
  for (const auto& d : dbg_nodes_)
    fprintf(f, "%.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %d %d %d %d %d %d\n", d.p(0), d.p(1), d.p(2),
            d.v(0), d.v(1), d.v(2), d.g, d.f, d.t, d.add, d.r_close, d.r_vel, d.r_same, d.r_dyn, d.r_static);
  /* lat cat ban do 10 x 10 m quanh diem xuat phat: 0 trong, 1 vat can that (da phinh), 2 chi vet quet */
  const double res = 0.1;
  const int nn = 101;
  for (double z : {sp(2), 1.0}) {
    fprintf(f, "map %.2f %.2f %.2f %.2f %d\n", z, sp(0) - 5.0, sp(1) - 5.0, res, nn);
    for (int iy = 0; iy < nn; ++iy) {
      for (int ix = 0; ix < nn; ++ix) {
        const Eigen::Vector3d q(sp(0) - 5.0 + ix * res, sp(1) - 5.0 + iy * res, z);
        int c = 0;
        if (edt_environment_->sdf_map_->getInflateOccupancy(q) == 1)
          c = edt_environment_->sdf_map_->getDynOnly(q) == 1 ? 2 : 1;
        fputc('0' + c, f);
      }
      fputc('\n', f);
    }
  }
  fclose(f);
}

int KinodynamicAstar::searchImpl(Eigen::Vector3d start_pt, Eigen::Vector3d start_v, Eigen::Vector3d start_a,
                                 Eigen::Vector3d end_pt, Eigen::Vector3d end_v, bool init, bool dynamic,
                                 double time_start)
{
  /* [CD2 21/10] Dai do cao, noi ra de chua do cao xuat phat. [30/10] Noi them QUANG PHANH theo van
     toc dung: truoc chi +-0.05 m, UAV da o 2.35 m (tren tran dai 2.0) ma con dang len 0.46 m/s -> moi
     buoc dau deu vuot zhi_ -> A* that bai 22 lan lien tiep, UAV bay tiep quy dao cu roi doi huong dot
     ngot (chay tay ngoai troi). Voi quang phanh, buoc phanh -max_acc_ luon nam trong dai. */
  const double vz_len = std::max(0.0, start_v(2)), vz_xuong = std::max(0.0, -start_v(2));
  zlo_ = std::min(z_min_, start_pt(2) - 0.05 - vz_xuong * vz_xuong / (2.0 * max_acc_));
  zhi_ = std::max(z_max_, start_pt(2) + 0.05 + vz_len * vz_len / (2.0 * max_acc_));
  start_vel_ = start_v;
  start_acc_ = start_a;

  PathNodePtr cur_node = path_node_pool_[0];
  cur_node->parent = NULL;
  cur_node->state.head(3) = start_pt;
  // [CD2] bong bong thoat chi bat khi diem xuat phat dang bi chiem
  search_start_  = start_pt;
  escape_active_ = start_escape_ > 0.0 &&
                   edt_environment_->sdf_map_->getInflateOccupancy(start_pt) == 1;
  cur_node->state.tail(3) = start_v;
  cur_node->index = posToIndex(start_pt);
  cur_node->g_score = 0.0;

  Eigen::VectorXd end_state(6);
  Eigen::Vector3i end_index;
  double time_to_goal;

  end_state.head(3) = end_pt;
  end_state.tail(3) = end_v;
  end_index = posToIndex(end_pt);
  cur_node->f_score = lambda_heu_ * estimateHeuristic(cur_node->state, end_state, time_to_goal);
  cur_node->node_state = IN_OPEN_SET;
  open_set_.push(cur_node);
  use_node_num_ += 1;

  cur_node->time = 0.0;   // [CD2 P3] thoi gian nut tinh tu diem xuat phat (che do 'dynamic' ghi de ben duoi)
  if (dynamic)
  {
    time_origin_ = time_start;
    cur_node->time = time_start;
    cur_node->time_idx = timeToIndex(time_start);
    expanded_nodes_.insert(cur_node->index, cur_node->time_idx, cur_node);
    // cout << "time start: " << time_start << endl;
  }
  else
    expanded_nodes_.insert(cur_node->index, cur_node);

  t_node0_ = cur_node->time;   // [CD2 P3]
  dyn_start_d_ = dyn_time_ ? edt_environment_->sdf_map_->dynPredMinDist(start_pt, t_base_) : 1e9;   // [CD2 P3]
  dyn_escape_ = dyn_time_ && start_escape_ > 0.0 && dyn_start_d_ < dyn_margin_;
  PathNodePtr neighbor = NULL;
  PathNodePtr terminate_node = NULL;
  bool init_search = init;
  const int tolerance = ceil(1 / resolution_);
  const ros::Time t_search_begin = ros::Time::now();   // [CD2 Indoor]
  int n_iter = 0;

  while (!open_set_.empty())
  {
    /* [CD2 Indoor] qua han thi bo cuoc: FSM se lap lai tu trang thai THAT cua UAV */
    if (max_search_time_ > 0.0 && (++n_iter & 63) == 0 &&
        (ros::Time::now() - t_search_begin).toSec() > max_search_time_) {
      cout << "[CD2] A* qua han " << max_search_time_ * 1000.0 << " ms, bo cuoc" << endl;
      return NO_PATH;
    }
    cur_node = open_set_.top();

    // Terminate?
    bool reach_horizon = (cur_node->state.head(3) - start_pt).norm() >= horizon_;
    bool near_end = abs(cur_node->index(0) - end_index(0)) <= tolerance &&
                    abs(cur_node->index(1) - end_index(1)) <= tolerance &&
                    abs(cur_node->index(2) - end_index(2)) <= tolerance;

    if (reach_horizon || near_end)
    {
      terminate_node = cur_node;
      retrievePath(terminate_node);
      if (near_end)
      {
        // Check whether shot traj exist
        estimateHeuristic(cur_node->state, end_state, time_to_goal);
        shot_t0_ = cur_node->time - t_node0_;   // [CD2 P3]
        computeShotTraj(cur_node->state, end_state, time_to_goal);
        if (init_search)
          ROS_ERROR("Shot in first search loop!");
      }
    }
    if (reach_horizon)
    {
      if (is_shot_succ_)
      {
        std::cout << "reach end" << std::endl;
        return REACH_END;
      }
      else
      {
        std::cout << "reach horizon" << std::endl;
        return REACH_HORIZON;
      }
    }

    if (near_end)
    {
      if (is_shot_succ_)
      {
        std::cout << "reach end" << std::endl;
        return REACH_END;
      }
      else if (cur_node->parent != NULL)
      {
        std::cout << "near end" << std::endl;
        return NEAR_END;
      }
      else
      {
        std::cout << "no path" << std::endl;
        return NO_PATH;
      }
    }
    open_set_.pop();
    cur_node->node_state = IN_CLOSE_SET;
    iter_num_ += 1;
    DbgNode dn{cur_node->state.head(3), cur_node->state.tail(3), cur_node->g_score, cur_node->f_score,
               cur_node->time, 0, 0, 0, 0, 0, 0};   // [CD2 21/10] log chan doan

    double res = 1 / 2.0, time_res = 1 / 1.0, time_res_init = 1 / 20.0;
    Eigen::Matrix<double, 6, 1> cur_state = cur_node->state;
    Eigen::Matrix<double, 6, 1> pro_state;
    vector<PathNodePtr> tmp_expand_nodes;
    Eigen::Vector3d um;
    double pro_t;
    vector<Eigen::Vector3d> inputs;
    vector<double> durations;
    const bool buoc_dau = init_search;   // [M7 26/12] buoc dau chi co mot dau vao = start_acc_, khong the ep giam toc
    if (init_search)
    {
      inputs.push_back(start_acc_);
      for (double tau = time_res_init * init_max_tau_; tau <= init_max_tau_ + 1e-3;
           tau += time_res_init * init_max_tau_)
        durations.push_back(tau);
      init_search = false;
    }
    else
    {
      for (double ax = -max_acc_; ax <= max_acc_ + 1e-3; ax += max_acc_ * res)
        for (double ay = -max_acc_; ay <= max_acc_ + 1e-3; ay += max_acc_ * res)
          for (double az = -max_acc_; az <= max_acc_ + 1e-3; az += max_acc_ * res)
          {
            um << ax, ay, az;
            inputs.push_back(um);
          }
      for (double tau = time_res * max_tau_; tau <= max_tau_; tau += time_res * max_tau_)
        durations.push_back(tau);
    }

    // cout << "cur state:" << cur_state.head(3).transpose() << endl;
    for (int i = 0; i < inputs.size(); ++i)
      for (int j = 0; j < durations.size(); ++j)
      {
        um = inputs[i];
        double tau = durations[j];
        stateTransit(cur_state, pro_state, um, tau);
        pro_t = cur_node->time + tau;

        Eigen::Vector3d pro_pos = pro_state.head(3);

        // Check if in close set
        Eigen::Vector3i pro_id = posToIndex(pro_pos);
        int pro_t_id = timeToIndex(pro_t);
        PathNodePtr pro_node = dynamic ? expanded_nodes_.find(pro_id, pro_t_id) : expanded_nodes_.find(pro_id);
        if (pro_node != NULL && pro_node->node_state == IN_CLOSE_SET)
        {
          ++dn.r_close;
          if (init_search)
            std::cout << "close" << std::endl;
          continue;
        }

        // Check maximal velocity
        Eigen::Vector3d pro_v = pro_state.tail(3);
        bool v_bad = fabs(pro_v(0)) > max_vel_ || fabs(pro_v(1)) > max_vel_ || fabs(pro_v(2)) > max_vel_;
        /* [CD2 13/11] che do cham: thanh phan con vuot v_slow_ phai giam it nhat 0.25*max_acc*tau so voi nut cha */
        if (!v_bad && v_slow_ > 0.0 && !buoc_dau)
          for (int d = 0; d < 3; ++d)
            if (fabs(pro_v(d)) > v_slow_ && fabs(pro_v(d)) > fabs(cur_state(3 + d)) - 0.25 * max_acc_ * tau) v_bad = true;
        if (v_bad)
        {
          ++dn.r_vel;
          if (init_search)
            std::cout << "vel" << std::endl;
          continue;
        }

        // Check not in the same voxel
        Eigen::Vector3i diff = pro_id - cur_node->index;
        int diff_time = pro_t_id - cur_node->time_idx;
        if (diff.norm() == 0 && ((!dynamic) || diff_time == 0))
        {
          ++dn.r_same;
          if (init_search)
            std::cout << "same" << std::endl;
          continue;
        }

        // Check safety
        Eigen::Vector3d pos;
        Eigen::Matrix<double, 6, 1> xt;
        bool is_occ = false, by_dyn = false;   // [CD2 P3] by_dyn: bi loai do vat can dong theo thoi gian
        for (int k = 1; k <= check_num_; ++k)
        {
          double dt = tau * double(k) / double(check_num_);
          stateTransit(cur_state, xt, um, dt);
          pos = xt.head(3);
          if (pos(2) < zlo_ || pos(2) > zhi_ || occupiedForSearch(pos))   // [CD2] bong bong thoat + dai do cao
          {
            is_occ = true;
            break;
          }
          if (dynHit(pos, cur_node->time - t_node0_ + dt))   // [CD2 P3] vat can dong tai dung thoi diem
          {
            is_occ = true;
            by_dyn = true;
            break;
          }
        }
        if (is_occ)
        {
          if (by_dyn || edt_environment_->sdf_map_->getDynOnly(pos) == 1) ++dn.r_dyn; else ++dn.r_static;
          if (init_search)
            std::cout << "safe" << std::endl;
          continue;
        }

        double time_to_goal, tmp_g_score, tmp_f_score;
        tmp_g_score = (um.squaredNorm() + w_time_) * tau + cur_node->g_score;
        tmp_f_score = tmp_g_score + lambda_heu_ * estimateHeuristic(pro_state, end_state, time_to_goal);

        // Compare nodes expanded from the same parent
        bool prune = false;
        for (int j = 0; j < tmp_expand_nodes.size(); ++j)
        {
          PathNodePtr expand_node = tmp_expand_nodes[j];
          if ((pro_id - expand_node->index).norm() == 0 && ((!dynamic) || pro_t_id == expand_node->time_idx))
          {
            prune = true;
            if (tmp_f_score < expand_node->f_score)
            {
              expand_node->f_score = tmp_f_score;
              expand_node->g_score = tmp_g_score;
              expand_node->state = pro_state;
              expand_node->input = um;
              expand_node->duration = tau;
              expand_node->time = cur_node->time + tau;   // [CD2 P3] ca khi khong 'dynamic'
            }
            break;
          }
        }

        // This node end up in a voxel different from others
        if (!prune)
        {
          if (pro_node == NULL)
          {
            pro_node = path_node_pool_[use_node_num_];
            pro_node->index = pro_id;
            pro_node->state = pro_state;
            pro_node->f_score = tmp_f_score;
            pro_node->g_score = tmp_g_score;
            pro_node->input = um;
            pro_node->duration = tau;
            pro_node->parent = cur_node;
            pro_node->node_state = IN_OPEN_SET;
            pro_node->time = cur_node->time + tau;   // [CD2 P3] ca khi khong 'dynamic'
            if (dynamic)
              pro_node->time_idx = timeToIndex(pro_node->time);
            open_set_.push(pro_node);

            if (dynamic)
              expanded_nodes_.insert(pro_id, pro_node->time, pro_node);
            else
              expanded_nodes_.insert(pro_id, pro_node);

            tmp_expand_nodes.push_back(pro_node);
            ++dn.add;

            use_node_num_ += 1;
            if (use_node_num_ == allocate_num_)
            {
              cout << "run out of memory." << endl;
              return NO_PATH;
            }
          }
          else if (pro_node->node_state == IN_OPEN_SET)
          {
            if (tmp_g_score < pro_node->g_score)
            {
              // pro_node->index = pro_id;
              pro_node->state = pro_state;
              pro_node->f_score = tmp_f_score;
              pro_node->g_score = tmp_g_score;
              pro_node->input = um;
              pro_node->duration = tau;
              pro_node->parent = cur_node;
              pro_node->time = cur_node->time + tau;   // [CD2 P3]
            }
          }
          else
          {
            cout << "error type in searching: " << pro_node->node_state << endl;
          }
        }
      }
    if (!debug_dir_.empty()) dbg_nodes_.push_back(dn);   // [CD2 21/10]
    // init_search = false;
  }

  cout << "open set empty, no path!" << endl;
  cout << "use node num: " << use_node_num_ << endl;
  cout << "iter num: " << iter_num_ << endl;
  return NO_PATH;
}

void KinodynamicAstar::setParam(ros::NodeHandle& nh)
{
  nh.param("search/max_tau", max_tau_, -1.0);
  nh.param("search/init_max_tau", init_max_tau_, -1.0);
  nh.param("search/max_vel", max_vel_, -1.0);
  nh.param("search/max_acc", max_acc_, -1.0);
  nh.param("search/w_time", w_time_, -1.0);
  nh.param("search/horizon", horizon_, -1.0);
  nh.param("search/resolution_astar", resolution_, -1.0);
  nh.param("search/time_resolution", time_resolution_, -1.0);
  nh.param("search/lambda_heu", lambda_heu_, -1.0);
  nh.param("search/allocate_num", allocate_num_, -1);
  nh.param("search/check_num", check_num_, -1);
  nh.param("search/start_escape", start_escape_, 0.0);   // [CD2] 0 = tat
  start_escape_default_ = start_escape_;
  nh.param("search/debug_dir", debug_dir_, std::string(""));   // [CD2 21/10] rong = tat
  nh.param("search/z_min", z_min_, -1e5);   // [CD2 21/10]
  nh.param("search/dyn_time", dyn_time_, false);     // [CD2 P3] false = ban goc
  nh.param("search/dyn_margin", dyn_margin_, 0.3);   // [CD2 P3]
  nh.param("search/dyn_escape_floor", dyn_escape_floor_, 0.0);   // [CD2 P3 26/10] 0 = nhu cu (chi can ngoai than)
  nh.param("search/dyn_tmax", dyn_tmax_, 3.0);       // [CD2 P3]
  nh.param("search/z_max", z_max_, 1e5);    // [CD2 21/10]
  nh.param("search/shot_goal_zm", shot_goal_zm_, -1.0);   // [CD2 27/11] <= 0 = nhu cu
  if (shot_goal_zm_ > 0.0) ROS_WARN("[CD2 dich] one-shot toi dich duoc phep ra ngoai dai z toi z dich +- %.2f m", shot_goal_zm_);
  nh.param("search/max_search_time", max_search_time_, -1.0);   // [CD2 Indoor] <= 0 = tat
  escape_active_ = false;
  nh.param("search/optimistic", optimistic_, true);
  tie_breaker_ = 1.0 + 1.0 / 10000;

  double vel_margin;
  nh.param("search/vel_margin", vel_margin, 0.0);
  max_vel_ += vel_margin;
}

void KinodynamicAstar::retrievePath(PathNodePtr end_node)
{
  PathNodePtr cur_node = end_node;
  path_nodes_.push_back(cur_node);

  while (cur_node->parent != NULL)
  {
    cur_node = cur_node->parent;
    path_nodes_.push_back(cur_node);
  }

  reverse(path_nodes_.begin(), path_nodes_.end());
}
double KinodynamicAstar::estimateHeuristic(Eigen::VectorXd x1, Eigen::VectorXd x2, double& optimal_time)
{
  const Vector3d dp = x2.head(3) - x1.head(3);
  const Vector3d v0 = x1.segment(3, 3);
  const Vector3d v1 = x2.segment(3, 3);

  double c1 = -36 * dp.dot(dp);
  double c2 = 24 * (v0 + v1).dot(dp);
  double c3 = -4 * (v0.dot(v0) + v0.dot(v1) + v1.dot(v1));
  double c4 = 0;
  double c5 = w_time_;

  std::vector<double> ts = quartic(c5, c4, c3, c2, c1);

  double v_max = max_vel_ * 0.5;
  double t_bar = (x1.head(3) - x2.head(3)).lpNorm<Infinity>() / v_max;
  ts.push_back(t_bar);

  double cost = 100000000;
  double t_d = t_bar;

  for (auto t : ts)
  {
    if (t < t_bar)
      continue;
    double c = -c1 / (3 * t * t * t) - c2 / (2 * t * t) - c3 / t + w_time_ * t;
    if (c < cost)
    {
      cost = c;
      t_d = t;
    }
  }

  optimal_time = t_d;

  return 1.0 * (1 + tie_breaker_) * cost;
}

bool KinodynamicAstar::computeShotTraj(Eigen::VectorXd state1, Eigen::VectorXd state2, double time_to_goal)
{
  /* ---------- get coefficient ---------- */
  const Vector3d p0 = state1.head(3);
  const Vector3d dp = state2.head(3) - p0;
  const Vector3d v0 = state1.segment(3, 3);
  const Vector3d v1 = state2.segment(3, 3);
  const Vector3d dv = v1 - v0;
  double t_d = time_to_goal;
  MatrixXd coef(3, 4);
  end_vel_ = v1;

  Vector3d a = 1.0 / 6.0 * (-12.0 / (t_d * t_d * t_d) * (dp - v0 * t_d) + 6 / (t_d * t_d) * dv);
  Vector3d b = 0.5 * (6.0 / (t_d * t_d) * (dp - v0 * t_d) - 2 / t_d * dv);
  Vector3d c = v0;
  Vector3d d = p0;

  // 1/6 * alpha * t^3 + 1/2 * beta * t^2 + v0
  // a*t^3 + b*t^2 + v0*t + p0
  coef.col(3) = a, coef.col(2) = b, coef.col(1) = c, coef.col(0) = d;

  Vector3d coord, vel, acc;
  VectorXd poly1d, t, polyv, polya;
  Vector3i index;

  Eigen::MatrixXd Tm(4, 4);
  Tm << 0, 1, 0, 0, 0, 0, 2, 0, 0, 0, 0, 3, 0, 0, 0, 0;

  /* ---------- forward checking of trajectory ---------- */
  double t_delta = t_d / 10;
  for (double time = t_delta; time <= t_d; time += t_delta)
  {
    t = VectorXd::Zero(4);
    for (int j = 0; j < 4; j++)
      t(j) = pow(time, j);

    for (int dim = 0; dim < 3; dim++)
    {
      poly1d = coef.row(dim);
      coord(dim) = poly1d.dot(t);
      vel(dim) = (Tm * poly1d).dot(t);
      acc(dim) = (Tm * Tm * poly1d).dot(t);

      if (fabs(vel(dim)) > max_vel_ || fabs(acc(dim)) > max_acc_)
      {
        // cout << "vel:" << vel(dim) << ", acc:" << acc(dim) << endl;
        // return false;
      }
    }

    if (coord(0) < origin_(0) || coord(0) >= map_size_3d_(0) || coord(1) < origin_(1) || coord(1) >= map_size_3d_(1) ||
        coord(2) < origin_(2) || coord(2) >= map_size_3d_(2))
    {
      return false;
    }

    // if (edt_environment_->evaluateCoarseEDT(coord, -1.0) <= margin_) {
    //   return false;
    // }
    /* [CD2 27/11] dai do cao noi ra de chua z dich (+- shot_goal_zm_) */
    const double zlo_s = shot_goal_zm_ > 0.0 ? std::min(zlo_, state2(2) - shot_goal_zm_) : zlo_;
    const double zhi_s = shot_goal_zm_ > 0.0 ? std::max(zhi_, state2(2) + shot_goal_zm_) : zhi_;
    if (coord(2) < zlo_s || coord(2) > zhi_s) return false;   // [CD2 21/10] dai do cao
    if (dynHit(coord, shot_t0_ + time)) return false;          // [CD2 P3]
    if (occupiedForSearch(coord))   // [CD2] co bong bong thoat
    {
      return false;
    }
  }
  coef_shot_ = coef;
  t_shot_ = t_d;
  is_shot_succ_ = true;
  return true;
}

vector<double> KinodynamicAstar::cubic(double a, double b, double c, double d)
{
  vector<double> dts;

  double a2 = b / a;
  double a1 = c / a;
  double a0 = d / a;

  double Q = (3 * a1 - a2 * a2) / 9;
  double R = (9 * a1 * a2 - 27 * a0 - 2 * a2 * a2 * a2) / 54;
  double D = Q * Q * Q + R * R;
  if (D > 0)
  {
    double S = std::cbrt(R + sqrt(D));
    double T = std::cbrt(R - sqrt(D));
    dts.push_back(-a2 / 3 + (S + T));
    return dts;
  }
  else if (D == 0)
  {
    double S = std::cbrt(R);
    dts.push_back(-a2 / 3 + S + S);
    dts.push_back(-a2 / 3 - S);
    return dts;
  }
  else
  {
    double theta = acos(R / sqrt(-Q * Q * Q));
    dts.push_back(2 * sqrt(-Q) * cos(theta / 3) - a2 / 3);
    dts.push_back(2 * sqrt(-Q) * cos((theta + 2 * M_PI) / 3) - a2 / 3);
    dts.push_back(2 * sqrt(-Q) * cos((theta + 4 * M_PI) / 3) - a2 / 3);
    return dts;
  }
}

vector<double> KinodynamicAstar::quartic(double a, double b, double c, double d, double e)
{
  vector<double> dts;

  double a3 = b / a;
  double a2 = c / a;
  double a1 = d / a;
  double a0 = e / a;

  vector<double> ys = cubic(1, -a2, a1 * a3 - 4 * a0, 4 * a2 * a0 - a1 * a1 - a3 * a3 * a0);
  double y1 = ys.front();
  double r = a3 * a3 / 4 - a2 + y1;
  if (r < 0)
    return dts;

  double R = sqrt(r);
  double D, E;
  if (R != 0)
  {
    D = sqrt(0.75 * a3 * a3 - R * R - 2 * a2 + 0.25 * (4 * a3 * a2 - 8 * a1 - a3 * a3 * a3) / R);
    E = sqrt(0.75 * a3 * a3 - R * R - 2 * a2 - 0.25 * (4 * a3 * a2 - 8 * a1 - a3 * a3 * a3) / R);
  }
  else
  {
    D = sqrt(0.75 * a3 * a3 - 2 * a2 + 2 * sqrt(y1 * y1 - 4 * a0));
    E = sqrt(0.75 * a3 * a3 - 2 * a2 - 2 * sqrt(y1 * y1 - 4 * a0));
  }

  if (!std::isnan(D))
  {
    dts.push_back(-a3 / 4 + R / 2 + D / 2);
    dts.push_back(-a3 / 4 + R / 2 - D / 2);
  }
  if (!std::isnan(E))
  {
    dts.push_back(-a3 / 4 - R / 2 + E / 2);
    dts.push_back(-a3 / 4 - R / 2 - E / 2);
  }

  return dts;
}

void KinodynamicAstar::init()
{
  /* ---------- map params ---------- */
  this->inv_resolution_ = 1.0 / resolution_;
  inv_time_resolution_ = 1.0 / time_resolution_;
  edt_environment_->sdf_map_->getRegion(origin_, map_size_3d_);

  cout << "origin_: " << origin_.transpose() << endl;
  cout << "map size: " << map_size_3d_.transpose() << endl;

  /* ---------- pre-allocated node ---------- */
  path_node_pool_.resize(allocate_num_);
  for (int i = 0; i < allocate_num_; i++)
  {
    path_node_pool_[i] = new PathNode;
  }

  phi_ = Eigen::MatrixXd::Identity(6, 6);
  use_node_num_ = 0;
  iter_num_ = 0;
}

void KinodynamicAstar::setEnvironment(const EDTEnvironment::Ptr& env)
{
  this->edt_environment_ = env;
}

void KinodynamicAstar::reset()
{
  expanded_nodes_.clear();
  path_nodes_.clear();

  std::priority_queue<PathNodePtr, std::vector<PathNodePtr>, NodeComparator> empty_queue;
  open_set_.swap(empty_queue);

  for (int i = 0; i < use_node_num_; i++)
  {
    PathNodePtr node = path_node_pool_[i];
    node->parent = NULL;
    node->node_state = NOT_EXPAND;
  }

  use_node_num_ = 0;
  iter_num_ = 0;
  is_shot_succ_ = false;
  has_path_ = false;
}

std::vector<Eigen::Vector3d> KinodynamicAstar::getKinoTraj(double delta_t)
{
  vector<Vector3d> state_list;

  /* ---------- get traj of searching ---------- */
  PathNodePtr node = path_nodes_.back();
  Matrix<double, 6, 1> x0, xt;

  while (node->parent != NULL)
  {
    Vector3d ut = node->input;
    double duration = node->duration;
    x0 = node->parent->state;

    for (double t = duration; t >= -1e-5; t -= delta_t)
    {
      stateTransit(x0, xt, ut, t);
      state_list.push_back(xt.head(3));
    }
    node = node->parent;
  }
  reverse(state_list.begin(), state_list.end());
  /* ---------- get traj of one shot ---------- */
  if (is_shot_succ_)
  {
    Vector3d coord;
    VectorXd poly1d, time(4);

    for (double t = delta_t; t <= t_shot_; t += delta_t)
    {
      for (int j = 0; j < 4; j++)
        time(j) = pow(t, j);

      for (int dim = 0; dim < 3; dim++)
      {
        poly1d = coef_shot_.row(dim);
        coord(dim) = poly1d.dot(time);
      }
      state_list.push_back(coord);
    }
  }

  return state_list;
}

void KinodynamicAstar::getSamples(double& ts, vector<Eigen::Vector3d>& point_set,
                                  vector<Eigen::Vector3d>& start_end_derivatives)
{
  /* ---------- path duration ---------- */
  double T_sum = 0.0;
  if (is_shot_succ_)
    T_sum += t_shot_;
  PathNodePtr node = path_nodes_.back();
  while (node->parent != NULL)
  {
    T_sum += node->duration;
    node = node->parent;
  }
  // cout << "duration:" << T_sum << endl;

  // Calculate boundary vel and acc
  Eigen::Vector3d end_vel, end_acc;
  double t;
  if (is_shot_succ_)
  {
    t = t_shot_;
    end_vel = end_vel_;
    for (int dim = 0; dim < 3; ++dim)
    {
      Vector4d coe = coef_shot_.row(dim);
      end_acc(dim) = 2 * coe(2) + 6 * coe(3) * t_shot_;
    }
  }
  else
  {
    t = path_nodes_.back()->duration;
    end_vel = node->state.tail(3);
    end_acc = path_nodes_.back()->input;
  }

  // Get point samples
  int seg_num = floor(T_sum / ts);
  seg_num = max(8, seg_num);
  ts = T_sum / double(seg_num);
  bool sample_shot_traj = is_shot_succ_;
  node = path_nodes_.back();

  for (double ti = T_sum; ti > -1e-5; ti -= ts)
  {
    if (sample_shot_traj)
    {
      // samples on shot traj
      Vector3d coord;
      Vector4d poly1d, time;

      for (int j = 0; j < 4; j++)
        time(j) = pow(t, j);

      for (int dim = 0; dim < 3; dim++)
      {
        poly1d = coef_shot_.row(dim);
        coord(dim) = poly1d.dot(time);
      }

      point_set.push_back(coord);
      t -= ts;

      /* end of segment */
      if (t < -1e-5)
      {
        sample_shot_traj = false;
        if (node->parent != NULL)
          t += node->duration;
      }
    }
    else
    {
      // samples on searched traj
      Eigen::Matrix<double, 6, 1> x0 = node->parent->state;
      Eigen::Matrix<double, 6, 1> xt;
      Vector3d ut = node->input;

      stateTransit(x0, xt, ut, t);

      point_set.push_back(xt.head(3));
      t -= ts;

      // cout << "t: " << t << ", t acc: " << T_accumulate << endl;
      if (t < -1e-5 && node->parent->parent != NULL)
      {
        node = node->parent;
        t += node->duration;
      }
    }
  }
  reverse(point_set.begin(), point_set.end());

  // calculate start acc
  Eigen::Vector3d start_acc;
  if (path_nodes_.back()->parent == NULL)
  {
    // no searched traj, calculate by shot traj
    start_acc = 2 * coef_shot_.col(2);
  }
  else
  {
    // input of searched traj
    start_acc = node->input;
  }

  start_end_derivatives.push_back(start_vel_);
  start_end_derivatives.push_back(end_vel);
  start_end_derivatives.push_back(start_acc);
  start_end_derivatives.push_back(end_acc);
}

std::vector<PathNodePtr> KinodynamicAstar::getVisitedNodes()
{
  vector<PathNodePtr> visited;
  visited.assign(path_node_pool_.begin(), path_node_pool_.begin() + use_node_num_ - 1);
  return visited;
}

Eigen::Vector3i KinodynamicAstar::posToIndex(Eigen::Vector3d pt)
{
  Vector3i idx = ((pt - origin_) * inv_resolution_).array().floor().cast<int>();

  // idx << floor((pt(0) - origin_(0)) * inv_resolution_), floor((pt(1) -
  // origin_(1)) * inv_resolution_),
  //     floor((pt(2) - origin_(2)) * inv_resolution_);

  return idx;
}

int KinodynamicAstar::timeToIndex(double time)
{
  int idx = floor((time - time_origin_) * inv_time_resolution_);
  return idx;
}

void KinodynamicAstar::stateTransit(Eigen::Matrix<double, 6, 1>& state0, Eigen::Matrix<double, 6, 1>& state1,
                                    Eigen::Vector3d um, double tau)
{
  for (int i = 0; i < 3; ++i)
    phi_(i, i + 3) = tau;

  Eigen::Matrix<double, 6, 1> integral;
  integral.head(3) = 0.5 * pow(tau, 2) * um;
  integral.tail(3) = tau * um;

  state1 = phi_ * state0 + integral;
}

}  // namespace fast_planner
