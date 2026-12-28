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



// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <thread>
#include <functional>   // [CD2 24/11]
#include <std_msgs/Float64MultiArray.h>

namespace fast_planner {

// SECTION interfaces for setup and query

FastPlannerManager::FastPlannerManager() {}

FastPlannerManager::~FastPlannerManager() { std::cout << "des manager" << std::endl; }

void FastPlannerManager::initPlanModules(ros::NodeHandle& nh) {
  /* read algorithm parameters */
  timing_pub_ = nh.advertise<std_msgs::Float64MultiArray>("/benchmark/timing", 20);  
  nh.param("manager/max_vel", pp_.max_vel_, -1.0);
  nh.param("manager/max_acc", pp_.max_acc_, -1.0);
  nh.param("manager/max_jerk", pp_.max_jerk_, -1.0);
  nh.param("manager/dynamic_environment", pp_.dynamic_, -1);
  /* [CD2] huong B: diem quy dao XA hon chan troi nay (giay) ma chi cham VET QUET
     (khong cham vat can that) thi KHONG bat lap lai ke hoach. < 0 = tat. */
  nh.param("manager/dyn_check_horizon", pp_.dyn_check_horizon_, -1.0);
  nh.param("manager/guide_ignore_dyn", guide_ignore_dyn_, false);   // [CD2 21/10]
  nh.param("manager/guide_zclamp", guide_zclamp_, false);           // [CD2 25/11] false = nhu cu
  nh.param("manager/late_jump_tol", late_jump_tol_, -1.0);         // [M7 02/12] <= 0 = tat (nhu cu)
  nh.param("manager/form_end_fixed", form_end_fixed_, false);       // [M7b 07/12] false = nhu cu
  nh.param("manager/late_vjump_tol", late_vjump_tol_, 0.3);
  nh.param("manager/late_discard_max", late_discard_max_, 2);
  nh.param("manager/late_min", late_min_, 0.0);                     // [M7 11/12] 0 = nhu cu
  nh.param("manager/late_keep_dodge", late_keep_dodge_, false);     // [M7 11/12] false = nhu cu
  nh.param("manager/late_dodge_fmax", late_dodge_fmax_, -1.0);     // [M7 11/12] <= 0 = khong gioi han
  nh.param("manager/late_dodge_kv", late_dodge_kv_, 3.4);
  nh.param("manager/late_dodge_mass", late_dodge_mass_, 0.98);
  if (late_keep_dodge_ && late_dodge_fmax_ > 0.0)
    ROS_WARN("[M7 11/12] (a) chi giu ke hoach ne khi buoc nhay luc ngang <= %.2f N (kv %.2f, m %.2f)", late_dodge_fmax_,
             late_dodge_kv_, late_dodge_mass_);
  if (late_jump_tol_ > 0.0 && (late_min_ > 0.0 || late_keep_dodge_))
    ROS_WARN("[M7 11/12] chong tre: chi xet khi tre > %.3f s; giu ke hoach ne vat can dong = %d", late_min_, (int)late_keep_dodge_);
  if (late_jump_tol_ > 0.0)
    ROS_WARN("[M7 02/12] chan ke hoach phat tre: lenh nhay > %.2f m hoac > %.2f m/s thi bo (toi da %d lan lien tiep)",
             late_jump_tol_, late_vjump_tol_, late_discard_max_);
  nh.param("manager/static_check_T", static_check_T_, -1.0);   // [M7 11/12] (d') <= 0 = ca quy dao (nhu cu)
  if (static_check_T_ > 0.0)
    ROS_WARN("[M7 11/12] (d') kiem tinh sau toi uu chi xet %.2f s dau quy dao", static_check_T_);
  nh.param("manager/khan_bo_bd", khan_bo_bd_, false);   // [M7 11/12] (b1)
  if (khan_bo_bd_) ROS_WARN("[M7 11/12] (b1) khan cap: A* het duong o moi bien -> thu them A* bo vung bat dinh");
  nh.param("manager/keep_start", keep_start_, false);   // [M7 12/12] (i)
  nh.param("manager/keep_start_amax", keep_start_amax_, 4.0);
  if (keep_start_)
    ROS_WARN("[M7 12/12] (i) gian thoi gian giu trang thai dau (khong doi u_1..u_5), tran |a| %.2f m/s2", keep_start_amax_);
  nh.param("manager/keep_start_amax_khan", keep_start_amax_khan_, -1.0);   // [M7 15/12] (i) tran theo ngu canh
  if (keep_start_ && keep_start_amax_khan_ > 0.0)
    ROS_WARN("[M7 15/12] (i) tran theo ngu canh: khan cap %.2f m/s2, con lai %.2f m/s2", keep_start_amax_khan_, keep_start_amax_);
  nh.param("manager/form_wait", form_wait_, false);   // [M7 26/12] doi hinh cho nhau
  nh.param("manager/form_wait_lo", form_wait_lo_, 2.0);
  nh.param("manager/form_wait_hi", form_wait_hi_, 4.0);
  nh.param("manager/form_wait_vmin", form_wait_vmin_, 0.6);
  nh.param("manager/form_wait_dyn", form_wait_dyn_, 0.35);
  nh.param("manager/form_wait_near", form_wait_near_, 3.0);
  if (form_wait_)
    ROS_WARN("[M7 cho nhau] di truoc UAV cham nhat > %.1f m thi giam toc, >= %.1f m con %.2f m/s; khong cham khi VC < %.2f m", form_wait_lo_, form_wait_hi_,
             form_wait_vmin_, form_wait_dyn_);
  nh.param("astar/z_min", guide_zmin_, -1e5);                       // [CD2 25/11] cung dai voi A* toan cuc
  nh.param("astar/z_max", guide_zmax_, 1e5);
  if (guide_zclamp_)
    ROS_WARN("[CD2 25/11] duong toan cuc: diem xuat phat ngoai dai z [%.2f, %.2f] -> kep z vao dai", guide_zmin_, guide_zmax_);
  nh.param("manager/dyn_cost", pp_.dyn_cost_, false);                  // [CD2 P3]
  nh.param("manager/dyn_check_time", pp_.dyn_check_time_, false);      // [CD2 P3]
  nh.param("manager/dyn_check_margin", pp_.dyn_check_margin_, 0.2);
  nh.param("manager/dyn_check_tmax", pp_.dyn_check_tmax_, 1.5);
  nh.param("manager/dyn_static_min", pp_.dyn_static_min_, 0.05);
  nh.param("manager/dyn_post_margin", pp_.dyn_post_margin_, -1.0);    // [CD2 06/11]
  nh.param("manager/dyn_post_tmax", pp_.dyn_post_tmax_, 3.0);
  nh.param("manager/dyn_post_static_min", pp_.dyn_post_static_min_, -1.0);   // [CD2 07/11]
  nh.param("manager/dyn_post_wall", pp_.dyn_post_wall_, -1.0);               // [CD2 09/11]
  nh.param("manager/dyn_post_tol", pp_.dyn_post_tol_, 0.0);                  // [CD2 09/11]
  nh.param("manager/dyn_post_rescue", pp_.dyn_post_rescue_, false);          // [CD2 19/11]
  nh.param("manager/dyn_post_wall_all", pp_.dyn_post_wall_all_, false);      // [CD2 26/11]
  if (pp_.dyn_post_wall_all_ && pp_.dyn_post_wall_ > 0.0)
    ROS_WARN("[CD2 tuong] kiem tuong that >= %.3f m cho MOI ke hoach (sat thi giai lai lambda2 x2/x4/x8)", pp_.dyn_post_wall_);
  nh.param("manager/form_off_rescue", form_off_rescue_, false);   // [M7 23/12 han che 15] false = nhu cu
  if (form_off_rescue_)
    ROS_WARN("[M7 23/12] han che 15: khong ung vien giai lai nao dat bien (vat can dong / tuong that) -> thu them ung vien TAT doi hinh");
  nh.param("manager/dyn_margin_em", pp_.dyn_margin_em_, -1.0);               // [CD2 10/11]
  nh.param("manager/dyn_em_lib", pp_.dyn_em_lib_, false);                    // [CD2 24/11]
  nh.param("manager/dyn_em_T", pp_.dyn_em_T_, 1.5);                          // [CD2 24/11]
  nh.param("search/z_min", pp_.em_zmin_, -1e5);                              // [CD2 24/11] cung gioi han voi A*
  nh.param("search/z_max", pp_.em_zmax_, 1e5);
  if (pp_.dyn_em_lib_) ROS_WARN("[CD2 thao tac] thu vien thao tac khan cap BAT: chan troi %.2f s", pp_.dyn_em_T_);
  nh.param("manager/dyn_em_plan", pp_.dyn_em_plan_, -1.0);                   // [CD2 24/11]
  if (pp_.dyn_em_lib_ && pp_.dyn_em_plan_ > 0.0)
    ROS_WARN("[CD2 thao tac] goi thu vien ca khi ke hoach cuoi du doan < %.3f m", pp_.dyn_em_plan_);
  nh.param("manager/dyn_em_v2", pp_.dyn_em_v2_, false);                     // [CD2 24/11]
  if (pp_.dyn_em_lib_ && pp_.dyn_em_v2_)
    ROS_WARN("[CD2 thao tac] thu vien v2: uu tien tien ve dich, giu quy dao cu dat nguong, chan gia toc B-spline");
  nh.param("manager/dyn_em_keep0", pp_.dyn_em_keep0_, false);               // [CD2 25/11]
  if (pp_.dyn_em_lib_ && pp_.dyn_em_v2_ && pp_.dyn_em_keep0_)
    ROS_WARN("[CD2 thao tac] goi vi ke hoach du doan cham + 0 thao tac dat -> giu ke hoach A* (khong du phong max-min)");
  nh.param("manager/dyn_dv_thresh", pp_.dyn_dv_thresh_, -1.0);               // [CD2 13/11] huong 4
  nh.param("manager/dyn_dv_range", pp_.dyn_dv_range_, 0.5);
  nh.param("manager/dyn_dv_T", pp_.dyn_dv_T_, 3.0);
  nh.param("manager/dyn_slow_vel", pp_.dyn_slow_vel_, -1.0);                 // [CD2 13/11] huong 5
  nh.param("manager/dyn_slow_range", pp_.dyn_slow_range_, 1.0);
  nh.param("manager/dyn_slow_T", pp_.dyn_slow_T_, 2.0);
  nh.param("manager/yaw_mode", pp_.yaw_mode_, 0);
  nh.param("manager/yaw_hold_dist", pp_.yaw_hold_dist_, 1.0);
  nh.param("manager/clearance_threshold", pp_.clearance_, -1.0);
  nh.param("manager/local_segment_length", pp_.local_traj_len_, -1.0);
  nh.param("manager/control_points_distance", pp_.ctrl_pt_dist, -1.0);

  bool use_geometric_path, use_kinodynamic_path, use_topo_path, use_optimization, use_active_perception;
  nh.param("manager/use_geometric_path", use_geometric_path, false);
  nh.param("manager/use_kinodynamic_path", use_kinodynamic_path, false);
  nh.param("manager/use_topo_path", use_topo_path, false);
  nh.param("manager/use_optimization", use_optimization, false);

  local_data_.traj_id_ = 0;
  sdf_map_.reset(new SDFMap);
  sdf_map_->initMap(nh);
  edt_environment_.reset(new EDTEnvironment);
  edt_environment_->setMap(sdf_map_);

  if (use_geometric_path) {
    geo_path_finder_.reset(new Astar);
    geo_path_finder_->setParam(nh);
    geo_path_finder_->setEnvironment(edt_environment_);
    geo_path_finder_->init();
  }

  if (use_kinodynamic_path) {
    kino_path_finder_.reset(new KinodynamicAstar);
    kino_path_finder_->setParam(nh);
    kino_path_finder_->setEnvironment(edt_environment_);
    kino_path_finder_->init();
  }

  if (use_optimization) {
    bspline_optimizers_.resize(10);
    for (int i = 0; i < 10; ++i) {
      bspline_optimizers_[i].reset(new BsplineOptimizer);
      bspline_optimizers_[i]->setParam(nh);
      bspline_optimizers_[i]->setEnvironment(edt_environment_);
    }
  }

  if (use_topo_path) {
    topo_prm_.reset(new TopologyPRM);
    topo_prm_->setEnvironment(edt_environment_);
    topo_prm_->init(nh);
  }
}

void FastPlannerManager::publishTiming(double t_fe_ms, double t_be_ms, bool ok) {
  std_msgs::Float64MultiArray m;
  m.data.push_back(t_fe_ms);
  m.data.push_back(t_be_ms);
  m.data.push_back(ok ? 1.0 : 0.0);
  timing_pub_.publish(m);
}

bool FastPlannerManager::planGlobalPath(const Eigen::Vector3d& start, const Eigen::Vector3d& end,
                                        vector<Eigen::Vector3d>& path) {   // [CD1]
  t_global_ms_ = 0.0;
  if (!geo_path_finder_) return false;
  ros::Time t1 = ros::Time::now();
  geo_path_finder_->reset();
  geo_path_finder_->setTimeBase(ros::Time::now().toSec());   // [CD2 P3L]
  Eigen::Vector3d s0 = start;   // [CD2 25/11]
  if (guide_zclamp_ && (s0(2) < guide_zmin_ || s0(2) > guide_zmax_)) {
    s0(2) = std::min(std::max(s0(2), guide_zmin_), guide_zmax_);
    cout << "[CD2 25/11] duong toan cuc: diem xuat phat z " << start(2) << " ngoai dai -> tim tu z " << s0(2) << endl;
  }
  int status   = geo_path_finder_->search(s0, end, false, -1.0);
  t_global_ms_ = (ros::Time::now() - t1).toSec() * 1000.0;
  global_timeout_ = (status == Astar::TIMEOUT);   // [M7 02/12]
  if (status != Astar::REACH_END) return false;
  path = geo_path_finder_->getPath();
  if (geo_path_finder_->n_dyn_pen_ > 0) {   // [CD2 P3L] chan doan: duong toan cuc co ne lan dong khong
    Eigen::Vector3d p2 = path.back();
    double s = 0.0;
    for (size_t i = 1; i < path.size(); ++i) {
      s += (path[i] - path[i - 1]).norm();
      if (s >= 2.0) { p2 = path[i]; break; }
    }
    cout << "[CD2 P3L] duong toan cuc: " << geo_path_finder_->n_dyn_pen_ << " buoc bi phat vat can dong, diem 2 m: ("
         << p2(0) << ", " << p2(1) << ")" << endl;
  }
  return path.size() >= 2;
}

/* [CD1] Duong toan cuc cu (tu diem thu from) con trong tren ban do da nho khong. */
bool FastPlannerManager::globalPathFree(const vector<Eigen::Vector3d>& path, size_t from) {
  if (!geo_path_finder_) return false;
  ros::Time t1 = ros::Time::now();
  bool free = true;
  for (size_t i = from; i < path.size() && free; ++i) free = geo_path_finder_->pointFree(path[i]);
  t_global_ms_ = (ros::Time::now() - t1).toSec() * 1000.0;
  return free;
}

/* [CD1] Tam nhin: doan thang a-b khong cat o chiem dung nao (lay mau 0.05 m). KHONG dung
   khoang ho: chi can biet b co bi tuong che khong; giu khoang cach la viec cua A* cuc bo va bo
   toi uu. (Dung khoang ho 0.2 m thi o cua 0.9 m moi diem sau cua deu "khuat", dich tam chi con
   cach 0.3 m -> j_rms 14, do 14/10.) */
bool FastPlannerManager::segmentFree(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
  const int n = std::max(1, (int)std::ceil((b - a).norm() / 0.05));
  for (int i = 1; i <= n; ++i)
  {
    const Eigen::Vector3d p = a + (b - a) * (double(i) / n);
    if (edt_environment_->sdf_map_->getInflateOccupancy(p) == 1 && !(guide_ignore_dyn_ && inDynSweep(p))) return false;
  }
  return true;
}

void FastPlannerManager::setGlobalWaypoints(vector<Eigen::Vector3d>& waypoints) {
  plan_data_.global_waypoints_ = waypoints;
}

bool FastPlannerManager::checkTrajCollision(double& distance, bool real_only) {

  double t_now = (ros::Time::now() - local_data_.start_time_).toSec();

  double tm, tmp;
  local_data_.position_traj_.getTimeSpan(tm, tmp);
  Eigen::Vector3d cur_pt = local_data_.position_traj_.evaluateDeBoor(tm + t_now);

  double          radius = 0.0;
  Eigen::Vector3d fut_pt;
  double          fut_t = 0.02;

  while (radius < 6.0 && t_now + fut_t < local_data_.duration_) {
    fut_pt = local_data_.position_traj_.evaluateDeBoor(tm + t_now + fut_t);

    double dist = edt_environment_->evaluateCoarseEDT(fut_pt, -1.0);
    if (dist < 0.1) {
      /* [CD2] huong B. Vet quet chi dung cho dyn_sweep_T giay toi, nhung phep kiem
         nay soi toi ~6 m (~4 s). Diem UAV con lau moi toi ma "cham" vet quet thi
         khong phan anh nguy co that, chi lam lap lai ke hoach thua (do duoc: tuong
         quan so lan lap lai voi do dai duong +0.90). Vat can THAT thi van bat. */
      const bool chi_vet_quet = (real_only || (pp_.dyn_check_horizon_ > 0.0 && fut_t > pp_.dyn_check_horizon_)) &&
                                !edt_environment_->sdf_map_->nearRealOccupied(fut_pt, 0.15);
      if (!chi_vet_quet) {
        distance = radius;
        return false;
      }
    }
    /* [CD2 P3] Vat can dong theo thoi gian: diem quy dao tai (bay gio + fut_t) so voi vi tri du doan cua
       vat can TAI DUNG thoi diem do; chi tin du doan toi dyn_check_tmax_. */
    if (pp_.dyn_check_time_ && !real_only && fut_t <= pp_.dyn_check_tmax_ &&
        edt_environment_->sdf_map_->dynPredMinDist(fut_pt, ros::Time::now().toSec() + fut_t) < pp_.dyn_check_margin_) {
      distance = radius;
      return false;
    }

    radius = (fut_pt - cur_pt).norm();
    fut_t += 0.02;
  }

  return true;
}

bool FastPlannerManager::evalHold(const Eigen::Vector3d& p0, const Eigen::Vector3d& v0, const ros::Time& t0, double margin,
                                  double& d_cu, double& d_treo, double& tuong) {   // [M7 24/12]
  auto         map = edt_environment_->sdf_map_;
  const double now = ros::Time::now().toSec(), ts = t0.toSec(), t_cu = local_data_.start_time_.toSec();
  /* quy dao cu: het quy dao thi UAV treo o diem cuoi. Nhin ca chan troi du doan (3 s), khong phai 1,5 s cua phep kiem 20 Hz:
     phanh tu 1,5 m/s mat 1,25 s, doi toi 1,5 s thi da dung ngay truoc mat vat can (thu ep that bai 24/12, h9) */
  d_cu = 1e9;
  for (double t = std::max(now, ts); t <= now + pp_.dyn_post_tmax_ + 1e-6; t += 0.05) {
    const double s = std::min(std::max(t - t_cu, 0.0), local_data_.duration_);
    d_cu = std::min(d_cu, map->dynPredMinDistReal(local_data_.position_traj_.evaluateDeBoorT(s), t));
  }
  if (d_cu >= margin) return false;
  /* phanh deu theo huong dang bay (giong planStopTraj) roi treo */
  const double          a = 0.8 * pp_.max_acc_, s0 = v0.norm(), Tb = s0 / a;
  const Eigen::Vector3d u = s0 > 1e-3 ? Eigen::Vector3d(v0 / s0) : Eigen::Vector3d::Zero();
  const double          w0 = map->rawObstacleDist(p0, 0.4);
  d_treo = 1e9;
  tuong  = 1e9;
  for (double t = ts; t <= std::max(now + pp_.dyn_post_tmax_, ts + Tb) + 1e-6; t += 0.05) {
    const double          tb = std::min(t - ts, Tb);
    const Eigen::Vector3d p  = p0 + u * (s0 * tb - 0.5 * a * tb * tb);
    d_treo = std::min(d_treo, map->dynPredMinDistReal(p, t));
    if (t <= ts + Tb + 0.05) tuong = std::min(tuong, map->rawObstacleDist(p, 0.4));
  }
  /* tuong: khong duoc sat hon bien ke hoach (dyn_post_wall_), tru khi UAV von da o sat hon - luc do khong duoc lai gan them */
  return d_treo >= margin && tuong >= std::max(0.28, std::min(pp_.dyn_post_wall_, w0 - 0.01));
}

bool FastPlannerManager::evalClear(const Eigen::Vector3d& p0, const Eigen::Vector3d& v0, const Eigen::Vector3d& a0,
                                   const ros::Time& t0, double margin, Eigen::Matrix<double, 6, 3>& c, double& Tm,
                                   double& d_treo, double& tuong) {   // [M7 25/12]
  auto            map = edt_environment_->sdf_map_;
  const double    now = ros::Time::now().toSec(), ts = t0.toSec();
  const double    vmax = std::max(1.07 * pp_.max_vel_, v0.norm() + 0.05), amax = 1.33 * pp_.max_acc_;
  const double    wmin = std::max(0.28, std::min(pp_.dyn_post_wall_, map->rawObstacleDist(p0, 0.4) - 0.01));
  Eigen::Vector3d ori, size;
  map->getRegion(ori, size);
  double diem = -1e9;
  for (double r : { 0.6, 1.2, 1.8 })
    for (int h = 0; h < 16; ++h) {
      const double          th = h * M_PI / 8.0;
      const Eigen::Vector3d pe = p0 + r * Eigen::Vector3d(std::cos(th), std::sin(th), 0.0);
      if (pe(0) < ori(0) + 0.5 || pe(0) > ori(0) + size(0) - 0.5 || pe(1) < ori(1) + 0.5 || pe(1) > ori(1) + size(1) - 0.5) continue;
      for (double T : { 1.0, 1.3, 1.6, 2.0, 2.5 }) {
        Eigen::Matrix<double, 6, 3> q;
        Eigen::Matrix3d             A;
        const double                T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
        q.row(0) = p0; q.row(1) = v0; q.row(2) = 0.5 * a0;
        A << T3, T4, T5, 3 * T2, 4 * T3, 5 * T4, 6 * T, 12 * T2, 20 * T3;
        Eigen::Matrix3d b;
        b.row(0) = pe - p0 - v0 * T - 0.5 * a0 * T2;
        b.row(1) = -v0 - a0 * T;
        b.row(2) = -a0;
        q.bottomRows(3) = A.colPivHouseholderQr().solve(b);
        /* gioi han dong hoc (gia toc: bo 10 % dau, gia toc dau la cua quy dao dang bay) */
        bool dat = true;
        for (int i = 0; i <= 20 && dat; ++i) {
          const double t = T * i / 20.0;
          Eigen::Matrix<double, 1, 6> dv, da;
          dv << 0, 1, 2 * t, 3 * t * t, 4 * t * t * t, 5 * t * t * t * t;
          da << 0, 0, 2, 6 * t, 12 * t * t, 20 * t * t * t;
          if ((dv * q).norm() > vmax || (i >= 2 && (da * q).norm() > amax)) dat = false;
        }
        if (!dat) continue;   // thu T dai hon
        auto vt = [&](double t) -> Eigen::Vector3d {
          t = std::min(std::max(t, 0.0), T);
          Eigen::Matrix<double, 1, 6> s;
          s << 1, t, t * t, t * t * t, t * t * t * t, t * t * t * t * t;
          return (s * q).transpose();
        };
        double w = 1e9, d = 1e9;
        for (double t = 0.0; t <= T + 1e-6 && w >= wmin; t += 0.1) {
          const Eigen::Vector3d p = vt(t);
          if (p(2) < std::min(p0(2), 0.4) - 0.1) w = 0.0;
          w = std::min(w, map->rawObstacleDist(p, 0.4));
        }
        w = std::min(w, map->rawObstacleDist(pe, 0.4));
        if (w < wmin) break;   // huong nay sat tuong
        for (double t = ts; t <= now + pp_.dyn_post_tmax_ + 1e-6 && d >= margin; t += 0.05) d = std::min(d, map->dynPredMinDistReal(vt(t - ts), t));
        if (d < margin) break;
        const double s = std::min(d, 1.2) - 0.02 * T;
        if (s > diem) { diem = s; c = q; Tm = T; d_treo = d; tuong = w; }
        break;
      }
    }
  return diem > -1e8;
}

/* [CD2 13/11] Huong 4: co vat can nao da doi van toc qua dyn_dv_thresh_ so voi luc lap ke hoach, ma theo du doan
   MOI quy dao dang bay se cach no < dyn_dv_range_ trong dyn_dv_T_ giay toi khong. */
bool FastPlannerManager::dynVelChanged(int& id_out, double& dv_out, double& d_out) {
  if (pp_.dyn_dv_thresh_ <= 0.0) return false;
  auto         map   = edt_environment_->sdf_map_;
  const double now   = ros::Time::now().toSec();
  const double t_now = now - local_data_.start_time_.toSec();
  double       tm, tmp;
  local_data_.position_traj_.getTimeSpan(tm, tmp);
  for (int i = 0; i < map->dynPredNum(); ++i) {
    int             id;
    Eigen::Vector3d v;
    if (!map->dynPredVel(i, id, v)) continue;
    auto it = plan_dyn_vel_.find(id);
    if (it == plan_dyn_vel_.end()) continue;
    const double dv = (v - it->second).norm();
    if (dv < pp_.dyn_dv_thresh_) continue;
    double d = 1e9;
    for (double ft = 0.0; ft <= pp_.dyn_dv_T_ && t_now + ft < local_data_.duration_; ft += 0.05)
      d = std::min(d, map->dynPredDist(i, local_data_.position_traj_.evaluateDeBoor(tm + t_now + ft), now + ft));
    if (d < pp_.dyn_dv_range_) {
      id_out = id, dv_out = dv, d_out = d;
      return true;
    }
  }
  return false;
}

// !SECTION

// SECTION kinodynamic replanning

double FastPlannerManager::formWaitSpeed(const Eigen::Vector3d& p, const Eigen::Vector3d& v, double t_abs) {   // [M7 26/12]
  const auto&  opt = bspline_optimizers_[0];
  const auto&  sm  = edt_environment_->sdf_map_;
  const double r   = (form_goal_ - p).head<2>().norm();
  if (!opt->formationOn() || r < form_wait_near_) return -1.0;
  double truoc = 0.0;
  for (size_t k = 0; k < opt->formNb().size(); ++k) {
    Eigen::Vector3d c;
    if (!sm->neighborAt((int)k, t_abs, c)) continue;
    const Eigen::Vector2d dich_k = form_goal_.head<2>() + opt->formNb()[k] - opt->formSelf();
    truoc = std::max(truoc, (dich_k - c.head<2>()).norm() - r);
  }
  if (truoc <= form_wait_lo_) return -1.0;
  double d = 1e9;
  for (double t = 0.0; t <= 2.0 + 1e-6; t += 0.1) d = std::min(d, sm->dynPredMinDistObs(p + v * t, t_abs + t));
  if (d < form_wait_dyn_) {
    cout << "[M7 cho nhau] di truoc " << truoc << " m nhung vat can dong gan (" << d << " m) -> khong cham lai" << endl;
    return -1.0;
  }
  const double s  = std::min(1.0, (truoc - form_wait_lo_) / std::max(1e-6, form_wait_hi_ - form_wait_lo_));
  const double vs = pp_.max_vel_ - s * (pp_.max_vel_ - form_wait_vmin_);
  cout << "[M7 cho nhau] di truoc UAV cham nhat " << truoc << " m -> toc do toi da " << vs << " m/s" << endl;
  return vs;
}

bool FastPlannerManager::kinodynamicReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                           Eigen::Vector3d start_acc, Eigen::Vector3d end_pt,
                                           Eigen::Vector3d end_vel) {

  std::cout << "[kino replan]: -----------------------" << std::endl;
  cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << ", "
       << start_acc.transpose() << "\ngoal:" << end_pt.transpose() << ", " << end_vel.transpose()
       << endl;

  if ((start_pt - end_pt).norm() < 0.2) {
    cout << "Close goal" << endl;
    return false;
  }

  ros::Time t1, t2;

  /* [CD2 Indoor] Ban goc gan moc = luc BAT DAU lap ke hoach. Neu lap ke hoach mat 0.8 s,
     traj_server danh gia quy dao moi o t = 0.8 s -> lenh vi tri nhay ~1.2 m -> nghieng 75 do. */
  /* [CD2 16/10] Chi gan moc vao local_data_ khi lap ke hoach THANH CONG. Neu that bai, local_data_
     van mo ta quy dao cu ma traj_server dang bay; truoc day moc bi doi ngay tu dau ham nen moi
     phep tinh sau that bai (t = now - start_time) deu lech. */
  const ros::Time new_start_time = desired_start_time_.isZero() ? ros::Time::now() : desired_start_time_;
  const double t_du_doan = edt_environment_->sdf_map_->lastPredTime();   // [M7 26/12] du doan ma lan lap nay dung
  double       s_ke_hoach = 1e9;                                          // [M7 26/12] tuong that cua ke hoach duoc chon neu < nguong
  desired_start_time_            = ros::Time(0);
  double t_search = 0.0, t_opt = 0.0, t_adjust = 0.0;

  Eigen::Vector3d init_pos = start_pt;
  Eigen::Vector3d init_vel = start_vel;
  Eigen::Vector3d init_acc = start_acc;

  // kinodynamic path searching

  t1 = ros::Time::now();

  kino_path_finder_->reset();
  kino_path_finder_->setTimeBase(new_start_time.toSec());   // [CD2 P3] t = 0 cua A* = luc quy dao moi bat dau

  /* [CD2 13/11] Huong 5: sap giao cat vat can dong -> lap ke hoach o toc do thap (them thoi gian phan ung khi
     vat can doi toc do). Khong ap dung khi khan cap: luc do A* can moi lua chon. */
  bool cham = false;
  if (pp_.dyn_slow_vel_ > 0.0 && !khan_cap_) {
    double d = 1e9;
    for (double t = 0.0; t <= pp_.dyn_slow_T_ + 1e-6; t += 0.1)
      d = std::min(d, edt_environment_->sdf_map_->dynPredMinDist(start_pt + start_vel * t, new_start_time.toSec() + t));
    cham = d < pp_.dyn_slow_range_;
    if (cham)
      cout << "[CD2 cham] sap giao cat (bay thang se cach vat can dong " << d << " m trong " << pp_.dyn_slow_T_
           << " s) -> toc do toi da " << pp_.dyn_slow_vel_ << " m/s" << endl;
  }
  kino_path_finder_->setSlowVel(cham ? pp_.dyn_slow_vel_ : -1.0);
  const double v_cho = (form_wait_ && !khan_cap_) ? formWaitSpeed(start_pt, start_vel, new_start_time.toSec()) : -1.0;   // [M7 26/12]
  if (v_cho > 0.0) kino_path_finder_->setSlowVel(cham ? std::min(v_cho, pp_.dyn_slow_vel_) : v_cho);

  int status = kino_path_finder_->search(start_pt, start_vel, start_acc, end_pt, end_vel, true);

  if (status == KinodynamicAstar::NO_PATH) {
    cout << "[kino replan]: kinodynamic search fail!" << endl;
    if (v_cho > 0.0) {   // [M7 26/12] cho nhau khong duoc lam mat duong: tim lai o toc do binh thuong
      kino_path_finder_->setSlowVel(cham ? pp_.dyn_slow_vel_ : -1.0);
      cout << "[M7 cho nhau] bay cham khong tim duoc duong -> tim lai o toc do binh thuong" << endl;
    }

    // retry searching with discontinuous initial state
    kino_path_finder_->reset();
    status = kino_path_finder_->search(start_pt, start_vel, start_acc, end_pt, end_vel, false);

    /* [CD2 10/11] Khan cap (quy dao cu sap cham): bao that bai thi FSM bay tiep quy dao cu vao vat can
       (OUT 18 f6: 15 lan that bai, -0.11 m). Noi bien vat can dong cua A* tung 0.1 m toi dyn_margin_em_;
       duong tim duoc la diem dau cho bo toi uu (f_d) va P3H day ra xa them. */
    if (status == KinodynamicAstar::NO_PATH && khan_cap_ && pp_.dyn_margin_em_ > 0.0) {
      const double m0 = kino_path_finder_->getDynMargin();
      for (double m = m0 - 0.1; m >= pp_.dyn_margin_em_ - 1e-6; m -= 0.1) {
        kino_path_finder_->setDynMargin(m);
        kino_path_finder_->reset();
        status = kino_path_finder_->search(start_pt, start_vel, start_acc, end_pt, end_vel, false);
        cout << "[CD2 khan] A* bien " << m << " m: " << (status == KinodynamicAstar::NO_PATH ? "that bai" : "co duong")
             << endl;
        if (status != KinodynamicAstar::NO_PATH) break;
      }
      /* [M7 11/12] (b1) Vung bat dinh (vat can co the re: no +0,5 m sau 1 s) chan gan het thao tac o bien 0,1
         (c15 S0 h15: 2-4/73 thao tac qua -> 27-42 khi bo; S1 nhe h9: 20-24 -> 48-50). Lua chon con lai la bay quy dao
         cu da biet sap cham, nen thu mot lan A* tin du doan van toc deu, bien dyn_margin_em_. Bo toi uu (f_d, P3H)
         sau do VAN tinh vung bat dinh va day duong ra xa them. */
      if (status == KinodynamicAstar::NO_PATH && khan_bo_bd_) {
        kino_path_finder_->setDynMargin(pp_.dyn_margin_em_);
        edt_environment_->sdf_map_->setDynUncOff(true);
        kino_path_finder_->reset();
        status = kino_path_finder_->search(start_pt, start_vel, start_acc, end_pt, end_vel, false);
        edt_environment_->sdf_map_->setDynUncOff(false);
        cout << "[M7 b1] khan: A* bo vung bat dinh, bien " << pp_.dyn_margin_em_ << " m: "
             << (status == KinodynamicAstar::NO_PATH ? "that bai" : "co duong") << endl;
      }
      kino_path_finder_->setDynMargin(m0);
    }

    if (status == KinodynamicAstar::NO_PATH) {
      cout << "[kino replan]: Can't find path." << endl;
      /* [CD2] chan doan: diem xuat phat co nam TRONG vung cam khong? Neu co thi
         moi buoc di dau tien deu cham vung cam va bi loai -> "open set empty". */
      cout << "[CD2] tim duong that bai: diem xuat phat bi chiem = "
           << edt_environment_->sdf_map_->getInflateOccupancy(start_pt)
           << ", khoang cach toi vat can gan nhat = "
           << edt_environment_->sdf_map_->getDistance(start_pt) << " m" << endl;
      /* [CD2 24/11] Khan cap ma A* het duong o moi bien: thay vi bay tiep quy dao cu (k10 OUT h33 KUTNWB: 10 lan that
         bai trong 0,6 s cuoi, 0,219 m), chon mot thao tac trong thu vien. Van bao that bai cho publishTiming
         (N_fail giu nghia "lap ke hoach that bai") nhung tra true de FSM phat quy dao thao tac. */
      const bool em = khan_cap_ && pp_.dyn_em_lib_ && emergencyManeuver(start_pt, start_vel, start_acc, new_start_time, end_pt);
      publishTiming((ros::Time::now() - t1).toSec() * 1000.0 + t_global_ms_, 0.0, false);   // [CD1] + A* toan cuc
      t_global_ms_ = 0.0;
      return em;
    } else {
      cout << "[kino replan]: retry search success." << endl;
    }

  } else {
    cout << "[kino replan]: kinodynamic search success." << endl;
  }

  plan_data_.kino_path_ = kino_path_finder_->getKinoTraj(0.01);
  {   // [M7b 08/12 chan doan] trang thai A* + x cua duong A* (khong doi ket qua)
    static int dbg = -1;
    if (dbg < 0) { ros::NodeHandle pn("~"); bool b = false; pn.param("optimization/debug_terms", b, false); dbg = b ? 1 : 0; }
    if (dbg && !plan_data_.kino_path_.empty()) {
      double xmin = 1e9; for (auto& p : plan_data_.kino_path_) xmin = std::min(xmin, p(0));
      ROS_INFO("[chan doan] A* %s | x dau %.2f min %.2f cuoi %.2f | v0 x %.2f | dich x %.2f",
               status == KinodynamicAstar::REACH_END ? "REACH_END" : "HORIZON", plan_data_.kino_path_.front()(0), xmin,
               plan_data_.kino_path_.back()(0), start_vel(0), end_pt(0));
    }
  }

  t_search = (ros::Time::now() - t1).toSec();

  // parameterize the path to bspline

  double                  ts = pp_.ctrl_pt_dist / pp_.max_vel_;
  vector<Eigen::Vector3d> point_set, start_end_derivatives;
  kino_path_finder_->getSamples(ts, point_set, start_end_derivatives);

  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
  NonUniformBspline init(ctrl_pts, 3, ts);

  // bspline trajectory optimization

  t1 = ros::Time::now();

  int cost_function = BsplineOptimizer::NORMAL_PHASE;

  if (status != KinodynamicAstar::REACH_END) {
    // [M7b 07/12] form_end_fixed: f_F bat thi giu diem cuoi (xem planner_manager.h)
    if (!(form_end_fixed_ && bspline_optimizers_[0]->formationOn())) cost_function |= BsplineOptimizer::ENDPOINT;
  }

  const Eigen::MatrixXd ctrl_init = ctrl_pts;   // [CD2 P3] de giai lai khi f_d pham khoang ho tinh
  if (pp_.dyn_cost_) {
    cost_function |= BsplineOptimizer::DYNAMIC;
    bspline_optimizers_[0]->setDynStart(new_start_time.toSec());
    bspline_optimizers_[0]->setDynScale(1.0);
    bspline_optimizers_[0]->setFormScale(1.0);   // [M7 23/12 han che 15] luot toi uu chinh luon giu doi hinh
  }
  ctrl_pts = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_pts, ts, cost_function, 1, 1);
  /* [CD2 P3] Chot M5: f_d la chi phi mem, co the day quy dao vao vat can TINH (M5: dam tuong 6/6 khi bi
     don). Neu quy dao sau toi uu pham khoang ho tinh (ESDF < dyn_static_min_) thi giai lai voi f_d
     x0.5, x0.25, x0 — buoc cuoi bo han f_d nen luon con nghiem an toan voi vat can tinh. */
  auto staticOk = [&](const Eigen::MatrixXd& cp) {
    NonUniformBspline b(cp, 3, ts);
    const double T = static_check_T_ > 0.0 ? std::min(b.getTimeSum(), static_check_T_) : b.getTimeSum();   // [M7 11/12] (d')
    for (double t = 0.0; t <= T; t += 0.05) {
      Eigen::Vector3d p = b.evaluateDeBoorT(t);
      if (edt_environment_->evaluateCoarseEDT(p, -1.0) < pp_.dyn_static_min_) return false;
    }
    return true;
  };
  double sc_chon = 1.0;   // [CD2 26/11] he so f_d cua ke hoach dang chon (cho kiem tuong moi ke hoach)
  double fs_chon = 1.0;   // [M7 23/12 han che 15] he so doi hinh (form_scale) cua ke hoach dang chon: 1 = nhu cu, 0 = ung vien tat doi hinh
  if (pp_.dyn_cost_) {
    for (double sc : { 0.5, 0.25, 0.0 }) {
      if (staticOk(ctrl_pts)) break;
      cout << "[CD2 P3] f_d day quy dao vao vat can tinh -> giai lai voi f_d x" << sc << endl;
      bspline_optimizers_[0]->setDynScale(sc);
      ctrl_pts = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_init, ts, cost_function, 1, 1);
      sc_chon  = sc;
    }
    bspline_optimizers_[0]->setDynScale(1.0);
  }

  t_opt = (ros::Time::now() - t1).toSec();

  // iterative time adjustment

  t1 = ros::Time::now();
  /* [CD2 06/11] Gian thoi gian cua ban goc, tach thanh ham de dung lai khi giai lai voi f_d manh hon. */
  auto adjustTime = [&](const Eigen::MatrixXd& cp, double& ratio) {
    /* [M7 12/12] (i) gian thoi gian theo mot trong hai cach: giu = false nhu goc, true = khong doi u_1..u_5 */
    auto gian = [&](bool giu) {
      NonUniformBspline b(cp, 3, ts);
      b.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_);
      b.setKeepStart(giu);
      bool feasible = b.checkFeasibility(false);

      int iter_num = 0;
      while (!feasible && ros::ok()) {

        feasible = b.reallocateTime();

        if (++iter_num >= 3) break;
      }
      return b;
    };
    NonUniformBspline b0(cp, 3, ts);   // truoc khi gian: diem dau = trang thai yeu cau
    const double      to = b0.getTimeSum();
    NonUniformBspline b  = gian(false);
    if (keep_start_) {
      const Eigen::Vector3d v0 = b0.getDerivative().evaluateDeBoorT(0.0);
      const Eigen::Vector3d v1 = b.getDerivative().evaluateDeBoorT(0.0);
      if ((v1 - v0).norm() > 1e-3) {   // cach goc da doi van toc dau
        NonUniformBspline bk = gian(true);
        NonUniformBspline ak = bk.getDerivative().getDerivative();
        double            a_max = 0.0;
        for (double t = 0.0; t <= bk.getTimeSum(); t += 0.02) a_max = std::max(a_max, ak.evaluateDeBoorT(t).norm());
        /* [M7 15/12] tran theo ngu canh: khan cap dung keep_start_amax_khan_ (neu > 0), con lai keep_start_amax_ */
        const bool   khan = khan_cap_ && keep_start_amax_khan_ > 0.0;
        const double tran = khan ? keep_start_amax_khan_ : keep_start_amax_;
        const bool   giu  = a_max <= tran;
        cout << "[M7 i] gian thoi gian cat van toc dau " << v0.norm() << " -> " << v1.norm() << " m/s; giu dau: |a|max "
             << a_max << (khan ? " (khan, tran " : " (tran ") << tran << ")" << (giu ? " -> GIU" : " > tran -> dung cach goc") << endl;
        if (giu) b = bk;
      }
    }
    ratio = b.getTimeSum() / to;
    return b;
  };
  double            ratio;
  NonUniformBspline pos = adjustTime(ctrl_pts, ratio);
  t_adjust              = (ros::Time::now() - t1).toSec();

  /* [CD2 06/11] Kiem CUNG ke hoach SAU khi gian thoi gian. f_d la chi phi mem (d0 0.5, lambda9 5 can bang o
     ~0.22-0.25 m) va gian thoi gian lam lech them 0-8 cm, nen ke hoach phat ra co the da sat vat can dong
     hon le cua chinh planner (04/11: ca 3 luot T3 < 0.267 m deu do ke hoach chi cach 0.21-0.25 m). Neu
     khoang ho theo du doan trong dyn_post_tmax_ giay dau < dyn_post_margin_ thi giai lai tu nghiem A* voi
     f_d x2, x4, x8 (bo ung vien pham khoang ho tinh). Khong ung vien nao dat thi giu ung vien xa vat can
     nhat: van khong te hon ke hoach ban dau. */
  double d_ke_hoach = 1e9;   // [CD2 24/11] khoang ho du doan cua ke hoach cuoi (cho dyn_em_plan_)
  auto   dynClear   = [&](NonUniformBspline& b) {   // [CD2 26/11] dua ra ngoai de kiem tuong moi ke hoach dung chung
    const double T = std::min(b.getTimeSum(), pp_.dyn_post_tmax_);
    double       d = 1e9;
    for (double t = 0.0; t <= T; t += 0.02) {
      Eigen::Vector3d p = b.evaluateDeBoorT(t);
      d = std::min(d, edt_environment_->sdf_map_->dynPredMinDist(p, new_start_time.toSec() + t));
    }
    return d;
  };
  if (pp_.dyn_cost_ && pp_.dyn_post_margin_ > 0.0) {
    t1            = ros::Time::now();
    /* [CD2 07/11, sua 09/11] Nguong toi thieu toi TUONG cho ung vien giai lai. I3 hat 9 (f5): f_d x8 day ke
       hoach 0.5 m ve phia tuong, chinh ke hoach cach tuong that 0.263 m (< 0.267) ma van qua staticOk.
       ESDF luong tu theo o 0.1 m (= 0.1*sqrt(n)): 0.1 = o ngay sat vung phinh = tuong that 0.2-0.4 m;
       0.2 = >= 0.3 m. Nen staticOk ">= 0.05" chi chan vung phinh, va nguong 0.15 = cach vung phinh >= 2 o.
       So TUNG THOI DIEM tren tham so thoi gian chung ts (truoc gian thoi gian, cung xuat phat ctrl_init):
       ESDF_ung_vien(t) >= min(ESDF_ban_dau(t), dyn_post_static_min_) -> cho nao ke hoach ban dau cung sat
       (qua cua, hanh lang) thi van cho, cho rong thi khong duoc keo vao tuong. (08/11: so min CA quy dao bi
       vo hieu vi ke hoach ban dau hau nhu luon co mot diem 0.1.)
       [09/11] dyn_post_wall_ > 0: do bang rawObstacleDist (m toi mat o chiem THAT) thay ESDF luong tu -
       09/11 nguong ESDF 0.15 bo ca ung vien that ra cach tuong ~0.35 m (I4D-R1: dong tut 0.35 -> 0.28). */
    const bool   do_that = pp_.dyn_post_wall_ > 0.0;
    const double nguong  = do_that ? pp_.dyn_post_wall_ : pp_.dyn_post_static_min_;
    auto staticProfile = [&](const Eigen::MatrixXd& cp) {
      NonUniformBspline b(cp, 3, ts);
      const double      T = static_check_T_ > 0.0 ? std::min(b.getTimeSum(), static_check_T_) : b.getTimeSum();   // [M7 11/12] (d')
      vector<double>    s;
      for (double t = 0.0; t <= T; t += 0.02) {
        Eigen::Vector3d p = b.evaluateDeBoorT(t);
        s.push_back(do_that ? edt_environment_->sdf_map_->rawObstacleDist(p, nguong + 0.1)
                            : edt_environment_->evaluateCoarseEDT(p, -1.0));
      }
      return s;
    };
    auto minOf = [](const vector<double>& v) { return v.empty() ? -1.0 : *std::min_element(v.begin(), v.end()); };
    double d_best = dynClear(pos);
    if (d_best < pp_.dyn_post_margin_) {
      const double   d_dau     = d_best;
      double         sc_best   = 1.0;
      const bool     co_nguong = nguong > 0.0;
      vector<double> s0;
      if (co_nguong) s0 = staticProfile(ctrl_pts);
      double s_best = minOf(s0);
      for (double sc : { 2.0, 4.0, 8.0 }) {
        bspline_optimizers_[0]->setDynScale(sc);
        Eigen::MatrixXd cp = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_init, ts, cost_function, 1, 1);
        if (!staticOk(cp)) {
          cout << "[CD2 P3H] f_d x" << sc << " pham khoang ho tinh, bo" << endl;
          continue;
        }
        vector<double> s1;
        if (co_nguong) {
          s1      = staticProfile(cp);
          int bad = -1;
          for (size_t i = 0; i < std::min(s0.size(), s1.size()); ++i)
            if (s1[i] < std::min(s0[i] - pp_.dyn_post_tol_, nguong) - 1e-9) {
              bad = int(i);
              break;
            }
          if (bad >= 0) {
            cout << "[CD2 P3H] f_d x" << sc << " sat tuong luc t=" << 0.02 * bad << " s (" << (do_that ? "that " : "ESDF ")
                 << s1[bad] << " < min(ban dau " << s0[bad] << " - " << pp_.dyn_post_tol_ << ", " << nguong << ")), bo"
                 << endl;
            continue;
          }
        }
        double            r;
        NonUniformBspline b = adjustTime(cp, r);
        const double      d = dynClear(b);
        if (d > d_best) d_best = d, pos = b, ratio = r, sc_best = sc, s_best = minOf(s1);
        if (d_best >= pp_.dyn_post_margin_) break;
      }
      /* [M7 23/12 han che 15] f_d x1..x8 deu khong dat dyn_post_margin_ ma f_F dang bat: f_F van keo UAV ve vi tri doi hinh
         (vd vi tri doi hinh tren lan vat can dong, S1 c16 h5). Thu lai cac he so f_d voi f_F TAT (form_scale 0), cung luat
         loai ung vien nhu tren (staticOk, ho so tuong). Ung vien tat doi hinh chi duoc chon khi khoang ho du doan tot hon.
         Uu tien an toan hon doi hinh: chi bo doi hinh o ke hoach nay, ke hoach sau toi uu lai tu dau voi doi hinh. */
      if (form_off_rescue_ && d_best < pp_.dyn_post_margin_ && bspline_optimizers_[0]->formationOn()) {
        const double d_co_dh = d_best;
        bspline_optimizers_[0]->setFormScale(0.0);
        for (double sc : { 1.0, 2.0, 4.0, 8.0 }) {
          bspline_optimizers_[0]->setDynScale(sc);
          Eigen::MatrixXd cp = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_init, ts, cost_function, 1, 1);
          if (!staticOk(cp)) continue;
          vector<double> s1;
          if (co_nguong) {
            s1       = staticProfile(cp);
            bool sat = false;
            for (size_t i = 0; i < std::min(s0.size(), s1.size()) && !sat; ++i)
              sat = s1[i] < std::min(s0[i] - pp_.dyn_post_tol_, nguong) - 1e-9;
            if (sat) continue;
          }
          double            r;
          NonUniformBspline b = adjustTime(cp, r);
          const double      d = dynClear(b);
          if (d > d_best) d_best = d, pos = b, ratio = r, sc_best = sc, s_best = minOf(s1), fs_chon = 0.0;
          if (d_best >= pp_.dyn_post_margin_) break;
        }
        bspline_optimizers_[0]->setFormScale(fs_chon);   // cuu tuong ben duoi giai lai voi cung he so doi hinh
        cout << "[M7 han che 15] vat can dong: thu tat doi hinh, du doan " << d_co_dh << " -> " << d_best
             << (fs_chon == 0.0 ? " -> chon ung vien tat doi hinh, f_d x" : " -> khong tot hon, giu ke hoach giu doi hinh, f_d x")
             << sc_best << endl;
      }
      /* [CD2 19/11] Kiem tuong cho CHINH ke hoach duoc chon. Luat tuong o tren chi kiem ung vien x2/x4/x8 SO VOI
         x1; x1 (ke hoach goc, giu lai khi moi ung vien bi bo) khong bi kiem. k7 I3 hat 8: UAV bi kep giua hai dia
         bat dinh va tuong, x1 cach tuong that 0.248-0.258 m van duoc giu -> UAV cach tuong 0.264 m (< 0.267).
         Neu ke hoach duoc chon cach tuong that < nguong: giai lai voi f_d NHO hon (x0.5, x0.25), lay ung vien dau
         tien giu duoc nguong o moi diem, mien la khoang ho du doan mat khong qua 0.1 m va tam UAV khong vao vung
         du doan. Ly do: tuong biet chac, con vung bat dinh chi la bien du phong. Khong ung vien nao dat (vd qua
         cua hep, x1 sat tuong vi khong con cho) thi giu nhu cu. */
      if (pp_.dyn_post_rescue_ && do_that && co_nguong && s_best < nguong - 1e-9) {
        const double s_truoc = s_best, d_truoc = d_best, d_it_nhat = std::max(d_best - 0.1, 0.0);
        bool         cuu     = false;
        for (double sc : { 0.5, 0.25 }) {
          bspline_optimizers_[0]->setDynScale(sc);
          Eigen::MatrixXd cp = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_init, ts, cost_function, 1, 1);
          if (!staticOk(cp)) {
            cout << "[CD2 cuu tuong] f_d x" << sc << " pham khoang ho tinh, bo" << endl;
            continue;
          }
          const double s1 = minOf(staticProfile(cp));
          if (s1 < nguong - 1e-9) {
            cout << "[CD2 cuu tuong] f_d x" << sc << " tuong that " << s1 << " < " << nguong << ", bo" << endl;
            continue;
          }
          double            r;
          NonUniformBspline b = adjustTime(cp, r);
          const double      d = dynClear(b);
          if (d < d_it_nhat) {
            cout << "[CD2 cuu tuong] f_d x" << sc << " khoang ho du doan " << d << " < " << d_it_nhat << ", bo" << endl;
            continue;
          }
          pos = b, ratio = r, d_best = d, sc_best = sc, s_best = s1, cuu = true;
          break;
        }
        cout << "[CD2 cuu tuong] ke hoach chon cach tuong that " << s_truoc << " < " << nguong
             << (cuu ? " -> doi sang f_d x" : " -> khong ung vien nao dat, giu f_d x") << sc_best << " | tuong "
             << s_truoc << " -> " << s_best << ", du doan " << d_truoc << " -> " << d_best << endl;
      }
      bspline_optimizers_[0]->setDynScale(1.0);
      bspline_optimizers_[0]->setFormScale(1.0);   // [M7 23/12 han che 15]
      if (sc_best != 1.0) sc_chon = sc_best;   // [CD2 26/11] P3H / cuu tuong da doi ke hoach
      cout << "[CD2 P3H] ke hoach cach vat can dong " << d_dau << " m < " << pp_.dyn_post_margin_
           << " -> giai lai, chon f_d x" << sc_best << ": " << d_best << " m";
      if (co_nguong) cout << " | " << (do_that ? "tuong that" : "ESDF tuong") << " nho nhat " << minOf(s0) << " -> " << s_best;
      cout << endl;
    }
    d_ke_hoach = d_best;
    t_opt += (ros::Time::now() - t1).toSec();   // giai lai tinh vao thoi gian toi uu (t_be)
  }

  /* [CD2 26/11] Kiem tuong that cho MOI ke hoach (dyn_post_wall_all_). Truoc day kiem tuong that (P3H / cuu tuong)
     chi chay khi ke hoach bi giai lai vi vat can dong (khoang ho du doan < dyn_post_margin_). Con lai tuong chi co:
     phinh 0.2 + kiem FSM ESDF < 0.1 (cho o tu do dau tien sat vung phinh = tuong that ~0.2-0.3 m) va dist0 0.4 la chi
     phi MEM dat len diem kiem soat (duong cong cat goc sat hon diem kiem soat). k9 I5D hat 8 (KUTNWBRA): vong dau tuong
     mong, 3 diem kiem soat ESDF 0.15-0.25 < dist0, duong cong cach tuong that 0.252 m, vat can dong 0.92 m -> khong
     lop nao kiem -> UAV 0.257 m (< 0.267).
     Ke hoach dang chon cach tuong that < dyn_post_wall_ (o bat ky diem nao tren duong cong): giai lai tu nghiem A* voi
     trong so khoang cach lambda2 x2, x4, x8 (giu he so f_d cua ke hoach dang chon). Ung vien phai qua staticOk va co
     khoang ho du doan >= min(cua ke hoach dang chon, dyn_post_margin_) - tuc khong doi tuong lay vat can dong. Lay
     ung vien dau tien dat nguong; khong ung vien nao dat (vd xuat phat da sat tuong) thi lay ung vien xa tuong nhat
     neu xa hon >= 1 cm, khong thi giu nhu cu. */
  if (pp_.dyn_post_wall_all_ && pp_.dyn_post_wall_ > 0.0) {
    t1             = ros::Time::now();
    const double W = pp_.dyn_post_wall_;
    auto wallMin   = [&](NonUniformBspline& b) {
      const double T = static_check_T_ > 0.0 ? std::min(b.getTimeSum(), static_check_T_) : b.getTimeSum();   // [M7 11/12] (d')
      double       s = 1e9;
      for (double t = 0.0; t <= T; t += 0.02)
        s = std::min(s, edt_environment_->sdf_map_->rawObstacleDist(b.evaluateDeBoorT(t), W + 0.1));
      return s;
    };
    const double s_chon = wallMin(pos);
    if (s_chon < W - 1e-9) {
      const bool   co_dong = pp_.dyn_cost_;
      const double d_chon  = co_dong ? dynClear(pos) : 1e9;
      const double d_can   = (co_dong && pp_.dyn_post_margin_ > 0.0) ? std::min(d_chon, pp_.dyn_post_margin_) : d_chon;
      double             s_tot = s_chon, d_tot = d_chon, r_tot = ratio, k_tot = 1.0;
      NonUniformBspline  b_tot = pos;
      bool               dat   = false;
      if (co_dong) bspline_optimizers_[0]->setDynScale(sc_chon);
      bspline_optimizers_[0]->setFormScale(fs_chon);   // [M7 23/12 han che 15] giai lai voi he so doi hinh cua ke hoach dang chon
      bool tat_dh = fs_chon == 0.0;                    // [M7 23/12] ke hoach chon cuoi cung la ung vien tat doi hinh
      for (double k : { 2.0, 4.0, 8.0 }) {
        bspline_optimizers_[0]->setDistScale(k);
        Eigen::MatrixXd cp = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_init, ts, cost_function, 1, 1);
        if (!staticOk(cp)) {
          cout << "[CD2 tuong] lambda2 x" << k << " pham khoang ho tinh, bo" << endl;
          continue;
        }
        double            r;
        NonUniformBspline b = adjustTime(cp, r);
        const double      s = wallMin(b);
        const double      d = co_dong ? dynClear(b) : 1e9;
        if (d < d_can - 1e-9) {
          cout << "[CD2 tuong] lambda2 x" << k << " tuong " << s << " nhung khoang ho du doan " << d << " < " << d_can
               << ", bo" << endl;
          continue;
        }
        if (s > s_tot + 1e-9) s_tot = s, d_tot = d, r_tot = r, k_tot = k, b_tot = b;
        if (s >= W - 1e-9) {
          dat = true;
          break;
        }
      }
      /* [M7 23/12 han che 15] lambda2 x2..x8 deu khong dat W ma ke hoach dang chon con giu doi hinh: vi tri doi hinh sau / sat
         cot keo UAV vao (c23s2es h34, h37; S1 c16 h14; S1 khe hep). Thu lambda2 x1..x8 voi f_F TAT, cung luat (staticOk,
         khoang ho du doan >= d_can). Lay ung vien dau tien dat W; khong thi van so de lay ung vien xa tuong nhat. */
      if (!dat && form_off_rescue_ && fs_chon > 0.0 && bspline_optimizers_[0]->formationOn()) {
        bspline_optimizers_[0]->setFormScale(0.0);
        /* [M7 23/12 S2 h27] vong cuu tinh o tren co the da ha f_d ve x0,5 / x0,25 / x0 (sc_chon < 1), nen ung vien tat doi hinh
           bi giai ma khong ne vat can dong. Thu f_d x1 truoc, roi moi f_d dang dung. sc_chon >= 1 thi nhu cu. */
        vector<double> fd_thu = { sc_chon };
        if (co_dong && sc_chon < 1.0) fd_thu.insert(fd_thu.begin(), 1.0);
        double fd_tot = sc_chon;
        for (double fd : fd_thu) {
          if (co_dong) bspline_optimizers_[0]->setDynScale(fd);
          for (double k : { 1.0, 2.0, 4.0, 8.0 }) {
            bspline_optimizers_[0]->setDistScale(k);
            Eigen::MatrixXd cp = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_init, ts, cost_function, 1, 1);
            if (!staticOk(cp)) {
              cout << "[M7 han che 15] tat doi hinh, f_d x" << fd << " lambda2 x" << k << ": pham khoang ho tinh, bo" << endl;
              continue;
            }
            double            r;
            NonUniformBspline b = adjustTime(cp, r);
            const double      s = wallMin(b);
            const double      d = co_dong ? dynClear(b) : 1e9;
            const bool        bo = d < d_can - 1e-9;
            cout << "[M7 han che 15] tat doi hinh, f_d x" << fd << " lambda2 x" << k << ": tuong " << s << ", du doan " << d
                 << (bo ? " < " : " / can ") << d_can << (bo ? ", bo" : "") << endl;
            if (bo) continue;
            if (s > s_tot + 1e-9) s_tot = s, d_tot = d, r_tot = r, k_tot = k, b_tot = b, tat_dh = true, fd_tot = fd;
            if (s >= W - 1e-9) {
              dat = true;
              break;
            }
          }
          if (dat) break;
        }
        cout << "[M7 han che 15] tuong that: thu tat doi hinh -> " << (dat ? "dat" : "khong dat") << ", tuong " << s_chon
             << " -> " << s_tot;
        if (tat_dh) cout << " (ung vien tat doi hinh, f_d x" << fd_tot << ")";
        cout << endl;
      }
      bspline_optimizers_[0]->setDistScale(1.0);
      bspline_optimizers_[0]->setDynScale(1.0);
      bspline_optimizers_[0]->setFormScale(1.0);   // [M7 23/12 han che 15]
      const bool doi = dat || s_tot >= s_chon + 0.01;
      if (doi) {
        pos = b_tot, ratio = r_tot;
        if (d_ke_hoach < 1e8) d_ke_hoach = d_tot;
      }
      if (!dat) s_ke_hoach = doi ? s_tot : s_chon;   // [M7 26/12]
      cout << "[CD2 tuong] ke hoach cach tuong that " << s_chon << " < " << W
           << (dat ? " -> dat voi lambda2 x" : (doi ? " -> khong dat, lay xa nhat lambda2 x" : " -> khong ung vien nao tot hon, giu x"))
           << (doi ? k_tot : 1.0) << (doi && tat_dh ? " (tat doi hinh)" : "") << " | tuong " << s_chon << " -> " << (doi ? s_tot : s_chon) << ", du doan " << d_chon
           << " -> " << (doi ? d_tot : d_chon) << endl;
    }
    t_opt += (ros::Time::now() - t1).toSec();
  }

  cout << "[kino replan]: Reallocate ratio: " << ratio << endl;
  if (ratio > 3.0) ROS_ERROR("reallocate error.");

  /* [M7 02/12] Chan ke hoach phat tre (xem late_jump_tol_ trong planner_manager.h). So lenh traj_server SE phat ngay khi
     nhan quy dao nay (quy dao moi tai bay gio - moc) voi lenh dang phat (quy dao cu tai bay gio). */
  if (late_jump_tol_ > 0.0 && local_data_.duration_ > 0.0) {
    const ros::Time t_phat = ros::Time::now();
    const double    tre    = (t_phat - new_start_time).toSec();
    if (tre > late_min_) {   // [M7 11/12] late_min_ 0 = nhu cu
      const double t_cu  = std::min(std::max((t_phat - local_data_.start_time_).toSec(), 0.0), local_data_.duration_);
      const double t_moi = std::min(tre, pos.getTimeSum());
      const double dp = (pos.evaluateDeBoorT(t_moi) - local_data_.position_traj_.evaluateDeBoorT(t_cu)).norm();
      const double dv =
          (pos.getDerivative().evaluateDeBoorT(t_moi) - local_data_.velocity_traj_.evaluateDeBoorT(t_cu)).norm();
      const bool nhay = dp > late_jump_tol_ || dv > late_vjump_tol_;
      /* [M7 11/12] (a) GIU KE HOACH NE. Ne vat can dong = doi van toc nen ke hoach ne luon "nhay lenh"; o rung cot CD3
         11/12 lan BO la ke hoach ne (S0 hat 15: bo ke hoach ne 0,351 m, A* that bai 1,2 s, bay quy dao cu vao VC14).
         So khoang ho du doan toi vat can dong (ca UAV hang xom) cua quy dao cu va ke hoach moi tren CUNG cua so
         [bay gio, bay gio + dyn_post_tmax_]: quy dao cu < dyn_post_margin_ ma ke hoach moi xa hon -> NHAN du tre.
         Quy dao cu an toan theo du doan thi van BO nhu cu (lap lai khong nguy hiem). */
      bool ne = false;
      if (nhay && late_keep_dodge_ && pp_.dyn_post_margin_ > 0.0) {
        const double tnow = t_phat.toSec();
        double       d_cu = 1e9, d_moi = 1e9;
        for (double s = 0.0; s <= pp_.dyn_post_tmax_; s += 0.02) {
          const Eigen::Vector3d p_cu  = local_data_.position_traj_.evaluateDeBoorT(std::min(t_cu + s, local_data_.duration_));
          const Eigen::Vector3d p_moi = pos.evaluateDeBoorT(std::min(t_moi + s, pos.getTimeSum()));
          d_cu  = std::min(d_cu, edt_environment_->sdf_map_->dynPredMinDist(p_cu, tnow + s));
          d_moi = std::min(d_moi, edt_environment_->sdf_map_->dynPredMinDist(p_moi, tnow + s));
        }
        ne = d_cu < pp_.dyn_post_margin_ && d_moi > d_cu;
        /* [M7 11/12] (a) gioi han luc: buoc nhay lenh van toc + GIA TOC luc traj_server chuyen -> buoc nhay luc ngang
           |kv*dv + m*da|; lon thi tu the vot lo (CD3 S1 nhe hat 5: 4,76 N -> nghieng 39,9 do) -> khong giu, xu ly nhu cu. */
        const Eigen::Vector3d dv3 = pos.getDerivative().evaluateDeBoorT(t_moi) - local_data_.velocity_traj_.evaluateDeBoorT(t_cu);
        const Eigen::Vector3d da3 =
            pos.getDerivative().getDerivative().evaluateDeBoorT(t_moi) - local_data_.acceleration_traj_.evaluateDeBoorT(t_cu);
        const double dF = (late_dodge_kv_ * dv3.head<2>() + late_dodge_mass_ * da3.head<2>()).norm();
        const bool   luc_lon = ne && late_dodge_fmax_ > 0.0 && dF > late_dodge_fmax_;
        if (luc_lon) ne = false;
        cout << "[M7 tre] ke hoach phat tre " << tre << " s, lenh nhay " << dp << " m / " << dv << " m/s / " << da3.head<2>().norm()
             << " m/s2 (luc ngang " << dF << " N); du doan quy dao cu " << d_cu << " m, ke hoach moi " << d_moi << " m"
             << (ne ? " -> NHAN (ke hoach ne)" : (luc_lon ? " -> ne nhung luc nhay qua nguong, KHONG giu" : "")) << endl;
      }
      if (nhay && !ne && late_discards_ < late_discard_max_) {
        ++late_discards_;
        cout << "[M7 tre] ke hoach phat tre " << tre << " s, lenh nhay " << dp << " m / " << dv << " m/s -> BO (lan "
             << late_discards_ << "/" << late_discard_max_ << ")" << endl;
        publishTiming(t_search * 1000.0 + t_global_ms_, t_opt * 1000.0, false);
        t_global_ms_ = 0.0;
        return false;
      }
      if (nhay && !ne)
        cout << "[M7 tre] ke hoach phat tre " << tre << " s, lenh nhay " << dp << " m / " << dv << " m/s -> da bo "
             << late_discards_ << " lan lien tiep, NHAN" << endl;
    }
  }
  late_discards_ = 0;

  // save planned results

  local_data_.start_time_    = new_start_time;   // [CD2 16/10]
  plan_wall_   = s_ke_hoach;   // [M7 26/12] xem planner_manager.h
  plan_start_  = new_start_time;
  plan_made_t_ = ros::Time::now().toSec();
  plan_pred_t_ = t_du_doan;
  local_data_.position_traj_ = pos;

  double t_total = t_search + t_opt + t_adjust;
  cout << "[kino replan]: time: " << t_total << ", search: " << t_search << ", optimize: " << t_opt
       << ", adjust time:" << t_adjust << endl;

  pp_.time_search_   = t_search;
  pp_.time_optimize_ = t_opt;
  pp_.time_adjust_   = t_adjust;

  /* [CD2 13/11] Huong 4: ghi van toc tung vat can ma ke hoach nay da dung */
  if (pp_.dyn_dv_thresh_ > 0.0) {
    plan_dyn_vel_.clear();
    int             id;
    Eigen::Vector3d v;
    for (int i = 0; i < edt_environment_->sdf_map_->dynPredNum(); ++i)
      if (edt_environment_->sdf_map_->dynPredVel(i, id, v)) plan_dyn_vel_[id] = v;
  }

  publishTiming(t_search * 1000.0 + t_global_ms_, t_opt * 1000.0, true);   // [CD1] + A* toan cuc
  t_global_ms_ = 0.0;

  updateTrajInfo();

  /* [CD2 24/11] Khan cap ma ke hoach cuoi van du doan cham (< dyn_em_plan_): thu thu vien. Ke hoach moi vua dat vao
     local_data_ (start_time_ = new_start_time) nen emergencyManeuver so thao tac voi CHINH ke hoach nay tu dau; chi
     thay khi thao tac tot hon. Lan lap ke hoach nay van tinh la thanh cong (publishTiming o tren). */
  if (khan_cap_ && pp_.dyn_em_lib_ && pp_.dyn_em_plan_ > 0.0 && d_ke_hoach < pp_.dyn_em_plan_) {
    cout << "[CD2 thao tac] ke hoach cuoi du doan " << d_ke_hoach << " < " << pp_.dyn_em_plan_ << " -> thu thu vien"
         << endl;
    emergencyManeuver(start_pt, start_vel, start_acc, new_start_time, end_pt, "ke hoach du doan cham");
  }

  return true;
}

// !SECTION

// SECTION topological replanning

bool FastPlannerManager::planGlobalTraj(const Eigen::Vector3d& start_pos) {
  plan_data_.clearTopoPaths();

  // generate global reference trajectory

  vector<Eigen::Vector3d> points = plan_data_.global_waypoints_;
  if (points.size() == 0) std::cout << "no global waypoints!" << std::endl;

  points.insert(points.begin(), start_pos);

  // insert intermediate points if too far
  vector<Eigen::Vector3d> inter_points;
  const double            dist_thresh = 4.0;

  for (int i = 0; i < points.size() - 1; ++i) {
    inter_points.push_back(points.at(i));
    double dist = (points.at(i + 1) - points.at(i)).norm();

    if (dist > dist_thresh) {
      int id_num = floor(dist / dist_thresh) + 1;

      for (int j = 1; j < id_num; ++j) {
        Eigen::Vector3d inter_pt =
            points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
        inter_points.push_back(inter_pt);
      }
    }
  }

  inter_points.push_back(points.back());
  if (inter_points.size() == 2) {
    Eigen::Vector3d mid = (inter_points[0] + inter_points[1]) * 0.5;
    inter_points.insert(inter_points.begin() + 1, mid);
  }

  // write position matrix
  int             pt_num = inter_points.size();
  Eigen::MatrixXd pos(pt_num, 3);
  for (int i = 0; i < pt_num; ++i) pos.row(i) = inter_points[i];

  Eigen::Vector3d zero(0, 0, 0);
  Eigen::VectorXd time(pt_num - 1);
  for (int i = 0; i < pt_num - 1; ++i) {
    time(i) = (pos.row(i + 1) - pos.row(i)).norm() / (pp_.max_vel_);
  }

  time(0) *= 2.0;
  time(0) = max(1.0, time(0));
  time(time.rows() - 1) *= 2.0;
  time(time.rows() - 1) = max(1.0, time(time.rows() - 1));

  PolynomialTraj gl_traj = minSnapTraj(pos, zero, zero, zero, zero, time);

  auto time_now = ros::Time::now();
  global_data_.setGlobalTraj(gl_traj, time_now);

  // truncate a local trajectory

  double            dt, duration;
  Eigen::MatrixXd   ctrl_pts = reparamLocalTraj(0.0, dt, duration);
  NonUniformBspline bspline(ctrl_pts, 3, dt);

  global_data_.setLocalTraj(bspline, 0.0, duration, 0.0);
  local_data_.position_traj_ = bspline;
  local_data_.start_time_    = time_now;
  ROS_INFO("global trajectory generated.");

  updateTrajInfo();

  return true;
}

bool FastPlannerManager::topoReplan(bool collide) {
  ros::Time t1, t2;

  /* truncate a new local segment for replanning */
  ros::Time time_now = ros::Time::now();
  double    t_now    = (time_now - global_data_.global_start_time_).toSec();
  double    local_traj_dt, local_traj_duration;
  double    time_inc = 0.0;

  Eigen::MatrixXd   ctrl_pts = reparamLocalTraj(t_now, local_traj_dt, local_traj_duration);
  NonUniformBspline init_traj(ctrl_pts, 3, local_traj_dt);
  local_data_.start_time_ = time_now;

  if (!collide) {  // simply truncate the segment and do nothing
    refineTraj(init_traj, time_inc);
    local_data_.position_traj_ = init_traj;
    global_data_.setLocalTraj(init_traj, t_now, local_traj_duration + time_inc + t_now, time_inc);

  } else {
    plan_data_.initial_local_segment_ = init_traj;
    vector<Eigen::Vector3d> colli_start, colli_end, start_pts, end_pts;
    findCollisionRange(colli_start, colli_end, start_pts, end_pts);

    if (colli_start.size() == 1 && colli_end.size() == 0) {
      ROS_WARN("Init traj ends in obstacle, no replanning.");
      local_data_.position_traj_ = init_traj;
      global_data_.setLocalTraj(init_traj, t_now, local_traj_duration + t_now, 0.0);

    } else {
      NonUniformBspline best_traj;

      // local segment is in collision, call topological replanning
      /* search topological distinctive paths */
      ROS_INFO("[Topo]: ---------");
      plan_data_.clearTopoPaths();
      list<GraphNode::Ptr>            graph;
      vector<vector<Eigen::Vector3d>> raw_paths, filtered_paths, select_paths;
      topo_prm_->findTopoPaths(colli_start.front(), colli_end.back(), start_pts, end_pts, graph,
                               raw_paths, filtered_paths, select_paths);

      if (select_paths.size() == 0) {
        ROS_WARN("No path.");
        return false;
      }
      plan_data_.addTopoPaths(graph, raw_paths, filtered_paths, select_paths);

      /* optimize trajectory using different topo paths */
      ROS_INFO("[Optimize]: ---------");
      t1 = ros::Time::now();

      plan_data_.topo_traj_pos1_.resize(select_paths.size());
      plan_data_.topo_traj_pos2_.resize(select_paths.size());
      vector<thread> optimize_threads;
      for (int i = 0; i < select_paths.size(); ++i) {
        optimize_threads.emplace_back(&FastPlannerManager::optimizeTopoBspline, this, t_now,
                                      local_traj_duration, select_paths[i], i);
        // optimizeTopoBspline(t_now, local_traj_duration,
        // select_paths[i], origin_len, i);
      }
      for (int i = 0; i < select_paths.size(); ++i) optimize_threads[i].join();

      double t_opt = (ros::Time::now() - t1).toSec();
      cout << "[planner]: optimization time: " << t_opt << endl;
      selectBestTraj(best_traj);
      refineTraj(best_traj, time_inc);

      local_data_.position_traj_ = best_traj;
      global_data_.setLocalTraj(local_data_.position_traj_, t_now,
                                local_traj_duration + time_inc + t_now, time_inc);
    }
  }
  updateTrajInfo();
  return true;
}

void FastPlannerManager::selectBestTraj(NonUniformBspline& traj) {
  // sort by jerk
  vector<NonUniformBspline>& trajs = plan_data_.topo_traj_pos2_;
  sort(trajs.begin(), trajs.end(),
       [&](NonUniformBspline& tj1, NonUniformBspline& tj2) { return tj1.getJerk() < tj2.getJerk(); });
  traj = trajs[0];
}

void FastPlannerManager::refineTraj(NonUniformBspline& best_traj, double& time_inc) {
  ros::Time t1 = ros::Time::now();
  time_inc     = 0.0;
  double    dt, t_inc;
  const int max_iter = 1;

  // int cost_function = BsplineOptimizer::NORMAL_PHASE | BsplineOptimizer::VISIBILITY;
  Eigen::MatrixXd ctrl_pts      = best_traj.getControlPoint();
  int             cost_function = BsplineOptimizer::NORMAL_PHASE;

  best_traj.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_);
  double ratio = best_traj.checkRatio();
  std::cout << "ratio: " << ratio << std::endl;
  reparamBspline(best_traj, ratio, ctrl_pts, dt, t_inc);
  time_inc += t_inc;

  ctrl_pts  = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_pts, dt, cost_function, 1, 1);
  best_traj = NonUniformBspline(ctrl_pts, 3, dt);
  ROS_WARN_STREAM("[Refine]: cost " << (ros::Time::now() - t1).toSec()
                                    << " seconds, time change is: " << time_inc);
}

void FastPlannerManager::updateTrajInfo() {
  local_data_.velocity_traj_     = local_data_.position_traj_.getDerivative();
  local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
  local_data_.start_pos_         = local_data_.position_traj_.evaluateDeBoorT(0.0);
  local_data_.duration_          = local_data_.position_traj_.getTimeSum();
  local_data_.traj_id_ += 1;
}

void FastPlannerManager::reparamBspline(NonUniformBspline& bspline, double ratio,
                                        Eigen::MatrixXd& ctrl_pts, double& dt, double& time_inc) {
  int    prev_num    = bspline.getControlPoint().rows();
  double time_origin = bspline.getTimeSum();
  int    seg_num     = bspline.getControlPoint().rows() - 3;
  // double length = bspline.getLength(0.1);
  // int seg_num = ceil(length / pp_.ctrl_pt_dist);

  ratio = min(1.01, ratio);
  bspline.lengthenTime(ratio);
  double duration = bspline.getTimeSum();
  dt              = duration / double(seg_num);
  time_inc        = duration - time_origin;

  vector<Eigen::Vector3d> point_set;
  for (double time = 0.0; time <= duration + 1e-4; time += dt) {
    point_set.push_back(bspline.evaluateDeBoorT(time));
  }
  NonUniformBspline::parameterizeToBspline(dt, point_set, plan_data_.local_start_end_derivative_,
                                           ctrl_pts);
  // ROS_WARN("prev: %d, new: %d", prev_num, ctrl_pts.rows());
}

void FastPlannerManager::optimizeTopoBspline(double start_t, double duration,
                                             vector<Eigen::Vector3d> guide_path, int traj_id) {
  ros::Time t1;
  double    tm1, tm2, tm3;

  t1 = ros::Time::now();

  // parameterize B-spline according to the length of guide path
  int             seg_num = topo_prm_->pathLength(guide_path) / pp_.ctrl_pt_dist;
  Eigen::MatrixXd ctrl_pts;
  double          dt;

  ctrl_pts = reparamLocalTraj(start_t, duration, seg_num, dt);
  // std::cout << "ctrl pt num: " << ctrl_pts.rows() << std::endl;

  // discretize the guide path and align it with B-spline control points
  vector<Eigen::Vector3d> guide_pt;
  guide_pt = topo_prm_->pathToGuidePts(guide_path, int(ctrl_pts.rows()) - 2);

  guide_pt.pop_back();
  guide_pt.pop_back();
  guide_pt.erase(guide_pt.begin(), guide_pt.begin() + 2);

  // std::cout << "guide pt num: " << guide_pt.size() << std::endl;
  if (guide_pt.size() != int(ctrl_pts.rows()) - 6) ROS_WARN("what guide");

  tm1 = (ros::Time::now() - t1).toSec();
  t1  = ros::Time::now();

  // first phase, path-guided optimization

  bspline_optimizers_[traj_id]->setGuidePath(guide_pt);
  Eigen::MatrixXd opt_ctrl_pts1 = bspline_optimizers_[traj_id]->BsplineOptimizeTraj(
      ctrl_pts, dt, BsplineOptimizer::GUIDE_PHASE, 0, 1);

  plan_data_.topo_traj_pos1_[traj_id] = NonUniformBspline(opt_ctrl_pts1, 3, dt);

  tm2 = (ros::Time::now() - t1).toSec();
  t1  = ros::Time::now();

  // second phase, normal optimization

  Eigen::MatrixXd opt_ctrl_pts2 = bspline_optimizers_[traj_id]->BsplineOptimizeTraj(
      opt_ctrl_pts1, dt, BsplineOptimizer::NORMAL_PHASE, 1, 1);

  plan_data_.topo_traj_pos2_[traj_id] = NonUniformBspline(opt_ctrl_pts2, 3, dt);

  tm3 = (ros::Time::now() - t1).toSec();
  ROS_INFO("optimization %d cost %lf, %lf, %lf seconds.", traj_id, tm1, tm2, tm3);
}

Eigen::MatrixXd FastPlannerManager::reparamLocalTraj(double start_t, double& dt, double& duration) {
  /* get the sample points local traj within radius */

  vector<Eigen::Vector3d> point_set;
  vector<Eigen::Vector3d> start_end_derivative;

  global_data_.getTrajByRadius(start_t, pp_.local_traj_len_, pp_.ctrl_pt_dist, point_set,
                               start_end_derivative, dt, duration);

  /* parameterization of B-spline */

  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  plan_data_.local_start_end_derivative_ = start_end_derivative;
  // cout << "ctrl pts:" << ctrl_pts.rows() << endl;

  return ctrl_pts;
}

Eigen::MatrixXd FastPlannerManager::reparamLocalTraj(double start_t, double duration, int seg_num,
                                                     double& dt) {
  vector<Eigen::Vector3d> point_set;
  vector<Eigen::Vector3d> start_end_derivative;

  global_data_.getTrajByDuration(start_t, duration, seg_num, point_set, start_end_derivative, dt);
  plan_data_.local_start_end_derivative_ = start_end_derivative;

  /* parameterization of B-spline */
  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  // cout << "ctrl pts:" << ctrl_pts.rows() << endl;

  return ctrl_pts;
}

void FastPlannerManager::findCollisionRange(vector<Eigen::Vector3d>& colli_start,
                                            vector<Eigen::Vector3d>& colli_end,
                                            vector<Eigen::Vector3d>& start_pts,
                                            vector<Eigen::Vector3d>& end_pts) {
  bool               last_safe = true, safe;
  double             t_m, t_mp;
  NonUniformBspline* initial_traj = &plan_data_.initial_local_segment_;
  initial_traj->getTimeSpan(t_m, t_mp);

  /* find range of collision */
  double t_s = -1.0, t_e;
  for (double tc = t_m; tc <= t_mp + 1e-4; tc += 0.05) {

    Eigen::Vector3d ptc = initial_traj->evaluateDeBoor(tc);
    safe = edt_environment_->evaluateCoarseEDT(ptc, -1.0) < topo_prm_->clearance_ ? false : true;

    if (last_safe && !safe) {
      colli_start.push_back(initial_traj->evaluateDeBoor(tc - 0.05));
      if (t_s < 0.0) t_s = tc - 0.05;
    } else if (!last_safe && safe) {
      colli_end.push_back(ptc);
      t_e = tc;
    }

    last_safe = safe;
  }

  if (colli_start.size() == 0) return;

  if (colli_start.size() == 1 && colli_end.size() == 0) return;

  /* find start and end safe segment */
  double dt = initial_traj->getInterval();
  int    sn = ceil((t_s - t_m) / dt);
  dt        = (t_s - t_m) / sn;

  for (double tc = t_m; tc <= t_s + 1e-4; tc += dt) {
    start_pts.push_back(initial_traj->evaluateDeBoor(tc));
  }

  dt = initial_traj->getInterval();
  sn = ceil((t_mp - t_e) / dt);
  dt = (t_mp - t_e) / sn;
  // std::cout << "dt: " << dt << std::endl;
  // std::cout << "sn: " << sn << std::endl;
  // std::cout << "t_m: " << t_m << std::endl;
  // std::cout << "t_mp: " << t_mp << std::endl;
  // std::cout << "t_s: " << t_s << std::endl;
  // std::cout << "t_e: " << t_e << std::endl;

  if (dt > 1e-4) {
    for (double tc = t_e; tc <= t_mp + 1e-4; tc += dt) {
      end_pts.push_back(initial_traj->evaluateDeBoor(tc));
    }
  } else {
    end_pts.push_back(initial_traj->evaluateDeBoor(t_mp));
  }
}

// !SECTION

void FastPlannerManager::planYaw(const Eigen::Vector3d& start_yaw) {
  ROS_INFO("plan yaw");
  auto t1 = ros::Time::now();
  // calculate waypoints of heading

  auto&  pos      = local_data_.position_traj_;
  double duration = pos.getTimeSum();

  double dt_yaw  = 0.3;
  int    seg_num = ceil(duration / dt_yaw);
  dt_yaw         = duration / seg_num;

  const double            forward_t = 2.0;
  double                  last_yaw  = start_yaw(0);
  vector<Eigen::Vector3d> waypts;
  vector<int>             waypt_idx;

  // seg_num -> seg_num - 1 points for constraint excluding the boundary states

  for (int i = 0; i < seg_num; ++i) {
    double          tc = i * dt_yaw;
    Eigen::Vector3d pc = pos.evaluateDeBoorT(tc);
    double          tf = min(duration, tc + forward_t);
    Eigen::Vector3d pf = pos.evaluateDeBoorT(tf);
    Eigen::Vector3d pd = pf - pc;

    Eigen::Vector3d waypt;
    /* [CD2] Che do 2: UAV gan dung yen (dang phanh, nhuong vat can) thi huong pd chi
       la nhieu cua mot doan quy dao rat ngan, xoay toi 180 do trong vai phan giay.
       Giu nguyen huong mui thay vi bam theo no. */
    const bool giu_huong = pp_.yaw_mode_ >= 2 && pd.head<2>().norm() < pp_.yaw_hold_dist_;
    if (pd.norm() > 1e-6 && !giu_huong) {
      waypt(0) = atan2(pd(1), pd(0));
      waypt(1) = waypt(2) = 0.0;
      calcNextYaw(last_yaw, waypt(0));
    } else if (pp_.yaw_mode_ >= 1) {
      waypt = Eigen::Vector3d(last_yaw, 0.0, 0.0);  // ban goc: waypts.back() vo khi i = 0
    } else {
      waypt = waypts.back();
    }
    /* [CD2] Loi QUAN GOC cua ban goc: last_yaw khong bao gio duoc cap nhat, nen moi
       diem moc bi quy ve [-pi, pi] quanh goc XUAT PHAT thay vi quanh diem lien truoc.
       Khi huong bay vuot qua phia doi dien huong xuat phat, hai diem moc canh nhau
       lech ~2*pi va bo toi uu noi chung bang mot VONG XOAY TRON (do duoc: 490-560 do
       trong ~3 s, o 4/4 luot xoay manh). */
    if (pp_.yaw_mode_ >= 1) last_yaw = waypt(0);
    waypts.push_back(waypt);
    waypt_idx.push_back(i);
  }

  // calculate initial control points with boundary state constraints

  Eigen::MatrixXd yaw(seg_num + 3, 1);
  yaw.setZero();

  Eigen::Matrix3d states2pts;
  states2pts << 1.0, -dt_yaw, (1 / 3.0) * dt_yaw * dt_yaw, 1.0, 0.0, -(1 / 6.0) * dt_yaw * dt_yaw, 1.0,
      dt_yaw, (1 / 3.0) * dt_yaw * dt_yaw;
  yaw.block(0, 0, 3, 1) = states2pts * start_yaw;

  Eigen::Vector3d end_v = local_data_.velocity_traj_.evaluateDeBoorT(duration - 0.1);
  Eigen::Vector3d end_yaw(atan2(end_v(1), end_v(0)), 0, 0);
  // [CD2] che do 2: van toc cuoi ~0 (toi dich, dung lai) thi atan2 chi la nhieu
  /* [CD2 30/10] last_yaw da CONG DON (khong nam trong [-pi, pi]); calcNextYaw chi dung voi goc trong
     [-pi, pi] nen cong them (k - 1) vong khi |last_yaw| > 3*pi -> chay tay qua lai 40 phut, goc cuoi
     quy dao 257.6 -> 509.4 rad, UAV xoay 40 vong truoc dich, nghieng 76 do. Giu mui thi dung thang. */
  if (pp_.yaw_mode_ >= 2 && end_v.head<2>().norm() < 0.3)
    end_yaw(0) = last_yaw;
  else
    calcNextYaw(last_yaw, end_yaw(0));
  yaw.block(seg_num, 0, 3, 1) = states2pts * end_yaw;

  // solve
  bspline_optimizers_[1]->setWaypoints(waypts, waypt_idx);
  int cost_func = BsplineOptimizer::SMOOTHNESS | BsplineOptimizer::WAYPOINTS;
  yaw           = bspline_optimizers_[1]->BsplineOptimizeTraj(yaw, dt_yaw, cost_func, 1, 1);

  // update traj info
  local_data_.yaw_traj_.setUniformBspline(yaw, 3, dt_yaw);
  local_data_.yawdot_traj_    = local_data_.yaw_traj_.getDerivative();
  local_data_.yawdotdot_traj_ = local_data_.yawdot_traj_.getDerivative();

  vector<double> path_yaw;
  for (int i = 0; i < waypts.size(); ++i) path_yaw.push_back(waypts[i][0]);
  plan_data_.path_yaw_    = path_yaw;
  plan_data_.dt_yaw_      = dt_yaw;
  plan_data_.dt_yaw_path_ = dt_yaw;

  std::cout << "plan heading: " << (ros::Time::now() - t1).toSec() << std::endl;
}

void FastPlannerManager::calcNextYaw(const double& last_yaw, double& yaw) {
  // round yaw to [-PI, PI]

  double round_last = last_yaw;

  while (round_last < -M_PI) {
    round_last += 2 * M_PI;
  }
  while (round_last > M_PI) {
    round_last -= 2 * M_PI;
  }

  double diff = yaw - round_last;

  if (fabs(diff) <= M_PI) {
    yaw = last_yaw + diff;
  } else if (diff > M_PI) {
    yaw = last_yaw + diff - 2 * M_PI;
  } else if (diff < -M_PI) {
    yaw = last_yaw + diff + 2 * M_PI;
  }
}

/* [CD2 24/11] THU VIEN THAO TAC KHAN CAP (pp_.dyn_em_lib_). Kiem offline 24/11 tren k10 OUT h33 KUTNWB
   (thao_tac_offline.py): o moi moc t*-1,33 .. t*-0,3 s deu con 6-17/51 thao tac an toan that, va thao tac chon theo du
   doan + luat tuong cung an toan ca 5 moc (tre 0,05 va 0,10 s); phanh thang chi cuu duoc o moc som nhat - thao tac dung
   la LAO TOI qua khe truoc khi hop khep lai. A* chi nhan duong cach vung du doan >= bien (dat / khong dat) nen bao het
   duong; o day cham LIEN TUC (max-min) nen luon chon duoc mot thao tac "do te nhat".
   Ung vien: gia toc dich do lon max_acc theo 16 huong ngang x goc nang {-35, 0, +35} do, len thang, xuong thang, va
   phanh thang (-max_acc nguoc huong van toc toi khi dung). Gia toc chuyen tuyen tinh tu a0 sang gia toc dich trong
   0,1 s; toc do kep max_vel. Cham trong dyn_em_T_ giay (buoc 0,02 s): khoang ho du doan dynPredMinDist (vung bat dinh,
   hai nhanh, bien vung - dung cai planner thay), cach o chiem THAT rawObstacleDist (tran 0,4 m, buoc 0,04 s), do cao
   trong [search/z_min, z_max] noi theo diem xuat phat nhu A*. Thu tu: muc 2 = dat do cao va tuong >= W (dyn_post_wall_)
   -> lon nhat khoang ho du doan; muc 1 = dat do cao -> min(du doan, tuong); muc 0 = con lai. Sau chan troi them doan
   phanh deu toi dung (quy dao khong ket thuc o toc do cao). Chi dung khi B-spline cua thao tac TOT HON quy dao cu
   (cham cung cach, tu t0); khong thi giu hanh vi cu (FSM bay tiep quy dao cu). */
bool FastPlannerManager::emergencyManeuver(const Eigen::Vector3d& p0, const Eigen::Vector3d& v0, const Eigen::Vector3d& a0,
                                           const ros::Time& t0, const Eigen::Vector3d& goal, const char* ly_do) {
  /* [CD2 24/11] v2 (pp_.dyn_em_v2_), sau dot KUTNWBEP: 27/33 lan CHON lech huong ve dich > 90 do (max-min khoang ho
     khong co thanh phan tien ve dich), 7/33 lan thay ke hoach cu da dat nguong tren chan troi nay, g5 h33 doi 12 lan
     trong 1,2 s vi loi 0,01-0,02 m, k10 h29 B-spline gia toc 6,56 m/s2 (nghieng 40,5 do; UAV 1,73 m/s > max_vel bi kep
     van toc dot ngot o buoc dau mo phong). Sua:
       (a) trong cac thao tac DAT (muc 2 va du doan >= NG) chon thao tac TIEN VE DICH nhieu nhat (diem dung sau doan
           phanh gan dich hon); khong thao tac nao dat thi chon max-min nhu cu;
       (b) quy dao cu DAT tren chan troi nay thi giu; khong thi thao tac phai DAT, hoac hon it nhat LOI (cung muc);
       (c) kep van toc o max(max_vel, |v0|) thay vi max_vel; bo thao tac co gia toc B-spline > 1,5 max_acc
           (thu ung vien ke tiep theo thu tu, toi da 12). */
  const ros::Time tb  = ros::Time::now();
  auto            map = edt_environment_->sdf_map_;
  const double    T = pp_.dyn_em_T_, dt = 0.02, W = pp_.dyn_post_wall_ > 0.0 ? pp_.dyn_post_wall_ : 0.28;
  const double    amax = pp_.max_acc_, vmax = pp_.max_vel_, ta = t0.toSec();
  const double    zlo = std::min(pp_.em_zmin_, p0(2) - 0.05), zhi = std::max(pp_.em_zmax_, p0(2) + 0.05);
  const int       n = int(std::round(T / dt));
  if (amax <= 0.0 || vmax <= 0.0 || n < 1) return false;
  const bool   v2   = pp_.dyn_em_v2_;
  const double NG   = pp_.dyn_em_plan_ > 0.0 ? pp_.dyn_em_plan_ : 0.267;   // nguong "dat" cua khoang ho du doan
  const double vlim = v2 ? std::max(vmax, v0.norm()) : vmax;              // (c)
  const double alim = 1.5 * amax;                                          // (c)
  const double LOI  = 0.02;                                                // (b)
  struct Diem {
    double dyn = 1e9, wall = 1e9, Wn = 0.28;   // Wn = nguong tuong (struct cuc bo khong dung duoc bien W)
    bool   z_ok = true;
    int    muc() const { return z_ok ? (wall >= Wn ? 2 : 1) : 0; }
    double val() const { return muc() == 2 ? dyn : std::min(dyn, wall); }
    bool   hon(const Diem& o) const { return muc() != o.muc() ? muc() > o.muc() : val() > o.val() + 1e-9; }
    bool   dat(double ng) const { return muc() == 2 && dyn >= ng; }
  };
  auto cham = [&](const std::function<Eigen::Vector3d(double)>& pos) {
    Diem d;
    d.Wn = W;
    for (int k = 0; k <= n; ++k) {
      const Eigen::Vector3d p = pos(k * dt);
      d.dyn = std::min(d.dyn, map->dynPredMinDist(p, ta + k * dt));
      if (k % 2 == 0) d.wall = std::min(d.wall, map->rawObstacleDist(p, 0.4));
      if (p(2) < zlo || p(2) > zhi) d.z_ok = false;
    }
    return d;
  };
  // mo phong mot ung vien: vi tri moi dt trong [0, T]
  auto mo_phong = [&](const Eigen::Vector3d& a_dich, bool phanh, std::vector<Eigen::Vector3d>& P, Eigen::Vector3d& v_cuoi) {
    Eigen::Vector3d p = p0, v = v0;
    P.clear();
    for (int k = 0; k <= n; ++k) {
      P.push_back(p);
      Eigen::Vector3d a = a_dich;
      if (phanh) {
        const double s = v.norm();
        a = s > 0.05 ? Eigen::Vector3d(-amax * v / s) : Eigen::Vector3d(-v / dt);
      }
      const double r = std::min(k * dt / 0.1, 1.0);
      a = (1.0 - r) * a0 + r * a;
      v += a * dt;
      if (v.norm() > vlim) v *= vlim / v.norm();
      p += v * dt;
    }
    v_cuoi = v;
  };
  // them doan phanh deu toi dung sau chan troi (quy dao khong ket thuc o toc do cao)
  auto them_phanh = [&](const std::vector<Eigen::Vector3d>& P, const Eigen::Vector3d& vc) {
    std::vector<Eigen::Vector3d> path = P;
    Eigen::Vector3d              p = P.back(), v = vc;
    while (v.norm() > 1e-3) {
      const double          s = v.norm(), dv = std::min(s, amax * dt);
      const Eigen::Vector3d vn = v * (s - dv) / s;
      p += 0.5 * (v + vn) * dt;
      v = vn;
      path.push_back(p);
    }
    return path;
  };
  // lay mau 0.1 s -> B-spline, kem gia toc max cua B-spline
  const double tsb = 0.1;
  auto lam_bspline = [&](const std::vector<Eigen::Vector3d>& path, std::vector<Eigen::Vector3d>& pts, double& amx) {
    const int m = int(std::round(tsb / dt));
    pts.clear();
    for (size_t k = 0; k < path.size(); k += m) pts.push_back(path[k]);
    pts.push_back(path.back());
    pts.push_back(path.back());
    std::vector<Eigen::Vector3d> der = { v0, Eigen::Vector3d::Zero(), a0, Eigen::Vector3d::Zero() };
    Eigen::MatrixXd              cp;
    NonUniformBspline::parameterizeToBspline(tsb, pts, der, cp);
    NonUniformBspline b(cp, 3, tsb);
    NonUniformBspline acc = b.getDerivative().getDerivative();
    amx = 0.0;
    for (double t = 0.0; t <= acc.getTimeSum(); t += 0.02) amx = std::max(amx, acc.evaluateDeBoorT(t).norm());
    return b;
  };

  // quy dao cu tu t0
  const bool   co_cu = local_data_.traj_id_ > 0;
  const double t_cu = (t0 - local_data_.start_time_).toSec(), dur = local_data_.duration_;
  const Diem   dc   = co_cu ? cham([&](double t) {
                         return local_data_.position_traj_.evaluateDeBoorT(std::max(0.0, std::min(t_cu + t, dur)));
                       })
                            : Diem();
  if (v2 && co_cu && dc.dat(NG)) {   // (b)
    cout << "[CD2 thao tac] khan cap + " << ly_do << " -> GIU QUY DAO CU (dat tren " << T << " s: du doan " << dc.dyn
         << ", tuong " << dc.wall << ")" << endl;
    return false;
  }

  struct UngVien { std::string ten; Eigen::Vector3d a; bool phanh; };
  std::vector<UngVien> uv;
  for (int k = 0; k < 16; ++k)
    for (double ph : { -35.0, 0.0, 35.0 }) {
      const double th = k * 22.5 * M_PI / 180.0, f = ph * M_PI / 180.0;
      uv.push_back({ "ngang " + std::to_string(int(k * 22.5)) + " do, nang " + std::to_string(int(ph)),
                     amax * Eigen::Vector3d(cos(f) * cos(th), cos(f) * sin(th), sin(f)), false });
    }
  uv.push_back({ "len thang", Eigen::Vector3d(0, 0, amax), false });
  uv.push_back({ "xuong thang", Eigen::Vector3d(0, 0, -amax), false });
  uv.push_back({ "phanh thang", Eigen::Vector3d::Zero(), true });

  const int                                 N = int(uv.size());
  std::vector<Diem>                         D(N);
  std::vector<std::vector<Eigen::Vector3d>> duong(N);
  std::vector<double>                       tien(N);
  int                                       so_dat = 0;
  for (int i = 0; i < N; ++i) {
    std::vector<Eigen::Vector3d> P;
    Eigen::Vector3d              vc;
    mo_phong(uv[i].a, uv[i].phanh, P, vc);
    D[i]     = cham([&](double t) { return P[std::min(int(std::round(t / dt)), n)]; });
    duong[i] = them_phanh(P, vc);
    tien[i]  = (p0 - goal).norm() - (duong[i].back() - goal).norm();   // (a) tien ve dich (diem dung)
    so_dat += D[i].dat(NG);
  }
  /* [CD2 25/11] (d) Goi vi ke hoach cuoi du doan cham ma KHONG thao tac nao dat: giu ke hoach A* vua lap (nhu KUTNWB),
     khong du phong max-min. k9 I3T5 h8: du phong chon lien tuc 'ngang 180 do' = chay CUNG chieu hai vat can doc hanh
     lang -> bi don ~15 m, het gio (KUTNWB cung luc tre chi lui 4-5 m roi qua). A* het duong (khong con ke hoach nao
     khac) thi van du phong nhu cu. */
  if (v2 && pp_.dyn_em_keep0_ && so_dat == 0 && std::string(ly_do) == "ke hoach du doan cham") {
    cout << "[CD2 thao tac] khan cap + " << ly_do << " -> GIU KE HOACH A* (dat 0/" << N << ", khong du phong)" << endl;
    return false;
  }
  // thu tu xet: v2 + co thao tac dat -> cac thao tac dat theo tien ve dich, roi con lai theo max-min; khong thi max-min
  std::vector<int> ord(N);
  for (int i = 0; i < N; ++i) ord[i] = i;
  auto hon_mm = [&](int a, int b) { return D[a].muc() != D[b].muc() ? D[a].muc() > D[b].muc() : D[a].val() > D[b].val(); };
  if (v2 && so_dat > 0)
    std::stable_sort(ord.begin(), ord.end(), [&](int a, int b) {
      const bool da = D[a].dat(NG), db = D[b].dat(NG);
      if (da != db) return da;
      return da ? tien[a] > tien[b] : hon_mm(a, b);
    });
  else
    std::stable_sort(ord.begin(), ord.end(), hon_mm);

  int                          ib = -1, bo_gia_toc = 0;
  Diem                         df;
  double                       amx = 0.0;
  std::vector<Eigen::Vector3d> pts;
  NonUniformBspline            b;
  for (int r = 0; r < N && r < (v2 ? 12 : 1); ++r) {
    const int                    i = ord[r];
    std::vector<Eigen::Vector3d> pi;
    double                       ai;
    NonUniformBspline            bi = lam_bspline(duong[i], pi, ai);
    const double                 Ti = bi.getTimeSum();
    const Diem                   di = cham([&](double t) { return bi.evaluateDeBoorT(std::min(t, Ti)); });
    if (v2 && ai > alim) {   // (c)
      ++bo_gia_toc;
      continue;
    }
    if (v2 && D[i].dat(NG) && !di.dat(NG)) continue;   // B-spline lech ra ngoai nguong -> ung vien ke tiep
    ib = i, df = di, amx = ai, pts = pi, b = bi;
    break;
  }
  const double ms = (ros::Time::now() - tb).toSec() * 1000.0;
  if (ib < 0) {
    cout << "[CD2 thao tac] khan cap + " << ly_do << " -> GIU QUY DAO CU, khong thao tac nao qua kiem B-spline (bo gia toc "
         << bo_gia_toc << ") | quy dao cu: du doan " << dc.dyn << ", tuong " << dc.wall << " | " << ms << " ms" << endl;
    return false;
  }
  bool dung;
  if (!co_cu)
    dung = true;
  else if (!v2)
    dung = df.hon(dc);
  else   // (b)
    dung = df.dat(NG) || df.muc() > dc.muc() || (df.muc() == dc.muc() && df.val() >= dc.val() + LOI);
  cout << "[CD2 thao tac] khan cap + " << ly_do << " -> " << (dung ? "CHON " : "GIU QUY DAO CU, bo ") << uv[ib].ten
       << " | du doan " << D[ib].dyn << ", tuong " << D[ib].wall << " (B-spline " << df.dyn << ", " << df.wall
       << ", gia toc max " << amx << ") | quy dao cu: du doan " << dc.dyn << ", tuong " << dc.wall
       << (dc.z_ok ? "" : ", ra ngoai do cao");
  if (v2) cout << " | dat " << so_dat << "/" << N << ", tien " << tien[ib] << " m, bo gia toc " << bo_gia_toc;
  cout << " | " << ms << " ms" << endl;
  if (!dung) return false;
  local_data_.start_time_    = t0;
  local_data_.position_traj_ = b;
  plan_data_.kino_path_      = pts;
  updateTrajInfo();
  return true;
}

}  // namespace fast_planner
