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



#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <map>
#include <bspline_opt/bspline_optimizer.h>
#include <bspline/non_uniform_bspline.h>

#include <path_searching/astar.h>
#include <path_searching/kinodynamic_astar.h>
#include <path_searching/topo_prm.h>

#include <plan_env/edt_environment.h>

#include <plan_manage/plan_container.hpp>

#include <ros/ros.h>

namespace fast_planner {

// Fast Planner Manager
// Key algorithms of mapping and planning are called

class FastPlannerManager {
  // SECTION stable
public:
  FastPlannerManager();
  ~FastPlannerManager();

  /* main planning interface */
  bool kinodynamicReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                         Eigen::Vector3d end_pt, Eigen::Vector3d end_vel);
  bool planGlobalTraj(const Eigen::Vector3d& start_pos);
  bool topoReplan(bool collide);

  void planYaw(const Eigen::Vector3d& start_yaw);

  void initPlanModules(ros::NodeHandle& nh);
  void setGlobalWaypoints(vector<Eigen::Vector3d>& waypoints);

  bool checkTrajCollision(double& distance, bool real_only = false);   // [CD2] real_only: bo qua vet quet

  PlanParameters pp_;
  LocalTrajData local_data_;
  /* [CD2 Indoor] Neu khac 0: moc thoi gian (t = 0) cua quy dao sap lap. FSM dat bang thoi
     diem UAV se o trang thai xuat phat, de quy dao moi noi tiep quy dao cu dung luc. */
  ros::Time desired_start_time_;
  /* [CD2 10/11] FSM dat true khi quy dao cu sap cham (phep kiem 20 Hz): A* that bai voi bien dyn_margin
     thi thu lai voi bien nho dan (buoc 0.1) toi pp_.dyn_margin_em_ thay vi bao that bai. */
  bool khan_cap_ = false;
  /* [CD2 13/11] huong 4: van toc tung vat can dong (theo ma) luc lap ke hoach dang bay */
  std::map<int, Eigen::Vector3d> plan_dyn_vel_;
  bool dynVelChanged(int& id_out, double& dv_out, double& d_out);
  GlobalTrajData global_data_;
  MidPlanData plan_data_;
  EDTEnvironment::Ptr edt_environment_;
  ros::Publisher timing_pub_;
  void publishTiming(double t_fe_ms, double t_be_ms, bool ok);
  /* [CD1] Duong toan cuc: A* hinh hoc tren toan ban do da nho, khong gioi han ban kinh. */
  bool planGlobalPath(const Eigen::Vector3d& start, const Eigen::Vector3d& end,
                      vector<Eigen::Vector3d>& path);
  double t_global_ms_ = 0.0;   // [CD1] cong vao t_fe cua lan lap ke hoach ngay sau
  bool global_timeout_ = false;   // [M7 02/12] lan planGlobalPath gan nhat that bai vi qua astar/max_search_time
  /* [M7 02/12] CHAN KE HOACH PHAT TRE. Moc quy dao moi = luc ban giao (bay gio + replan_latency) da chon TRUOC khi lap; lap
     lau hon thi luc phat moc da qua, traj_server nhay vao giua quy dao moi. Neu luc phat lenh moi (vi tri / van toc tai
     bay gio) lech lenh dang bay > late_jump_tol_ m hoac > late_vjump_tol_ m/s thi BO ke hoach (bao that bai -> FSM lap
     lai tu trang thai lenh tai bay gio + tre), toi da late_discard_max_ lan lien tiep roi nhan. late_jump_tol_ <= 0 = tat. */
  double late_jump_tol_ = -1.0, late_vjump_tol_ = 0.3;
  /* [M7b 07/12] true = khi f_F bat, KHONG tha diem cuoi (ENDPOINT mem lambda4 0,01) luc A* chua toi dich tam: giu 3 diem
     dieu khien cuoi o trang thai A* da tim (phia truoc). Ly do: kich ban khe hep, sau khe f_F (lambda 0,5) keo diem
     cuoi cua UAV dau lui ve phia hai UAV sau -> ca doi cho nhau, tien-lui toi het gio. false = nhu cu. */
  bool form_end_fixed_ = false;
  int    late_discard_max_ = 2, late_discards_ = 0;
  bool globalPathFree(const vector<Eigen::Vector3d>& path, size_t from);   // [CD1]
  bool segmentFree(const Eigen::Vector3d& a, const Eigen::Vector3d& b);    // [CD1]
  bool guide_ignore_dyn_ = false;   // [CD2 21/10] tam nhin chon dich tam bo qua vet quet
  /* [CD2 25/11] Diem xuat phat ngoai dai do cao cua A* toan cuc (astar/z_min..z_max) thi tim tu diem cung (x, y),
     z kep vao dai (k9 I3T5 h8 KUTNWBEPGF: UAV ne len z 2,54 > 2,0 -> A* chi mo 1 nut, mat duong toan cuc ~27 s). */
  bool   guide_zclamp_ = false;
  double guide_zmin_ = -1e5, guide_zmax_ = 1e5;
  bool inDynSweep(const Eigen::Vector3d& p) {   // [CD2 21/10] o chi do vet quet
    return edt_environment_->sdf_map_->getInflateOccupancy(p) == 1 && edt_environment_->sdf_map_->getDynOnly(p) == 1;
  }
  bool dodgeTarget(const Eigen::Vector3d& p, const Eigen::Vector3d& goal, double margin,
                   Eigen::Vector3d& q) { return sdf_map_->dodgePoint(p, goal, margin, q); }   // [CD2]
  void setStartEscape(double r) { kino_path_finder_->setStartEscape(r); }                  // [CD2]

private:
  /* [CD2 24/11] Thu vien thao tac khan cap (pp_.dyn_em_lib_). true = da dat local_data_ bang thao tac duoc chon. */
  bool emergencyManeuver(const Eigen::Vector3d& p0, const Eigen::Vector3d& v0, const Eigen::Vector3d& a0,
                         const ros::Time& t0, const Eigen::Vector3d& goal, const char* ly_do = "A* het duong");
  /* main planning algorithms & modules */
  SDFMap::Ptr sdf_map_;

  unique_ptr<Astar> geo_path_finder_;
  unique_ptr<KinodynamicAstar> kino_path_finder_;
  unique_ptr<TopologyPRM> topo_prm_;
  vector<BsplineOptimizer::Ptr> bspline_optimizers_;

  void updateTrajInfo();

  // topology guided optimization

  void findCollisionRange(vector<Eigen::Vector3d>& colli_start, vector<Eigen::Vector3d>& colli_end,
                          vector<Eigen::Vector3d>& start_pts, vector<Eigen::Vector3d>& end_pts);

  void optimizeTopoBspline(double start_t, double duration, vector<Eigen::Vector3d> guide_path,
                           int traj_id);
  Eigen::MatrixXd reparamLocalTraj(double start_t, double& dt, double& duration);
  Eigen::MatrixXd reparamLocalTraj(double start_t, double duration, int seg_num, double& dt);

  void selectBestTraj(NonUniformBspline& traj);
  void refineTraj(NonUniformBspline& best_traj, double& time_inc);
  void reparamBspline(NonUniformBspline& bspline, double ratio, Eigen::MatrixXd& ctrl_pts, double& dt,
                      double& time_inc);

  // heading planning
  void calcNextYaw(const double& last_yaw, double& yaw);

  // !SECTION stable

  // SECTION developing

public:
  typedef unique_ptr<FastPlannerManager> Ptr;

  // !SECTION
};
}  // namespace fast_planner

#endif