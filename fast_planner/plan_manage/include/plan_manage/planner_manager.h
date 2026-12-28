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

  /* [M7 24/12] quy dao dang bay co sap cham khong (dyn_post_tmax_ = 3 giay toi) va phanh tu (p0, v0) tai t0 roi treo co an toan
     trong ca chan troi du doan khong. true = quy dao cu sap cham VA cho treo dat. */
  bool evalHold(const Eigen::Vector3d& p0, const Eigen::Vector3d& v0, const ros::Time& t0, double margin, double& d_cu,
                double& d_treo, double& tuong);
  /* [M7 25/12] Cho phanh thang khong an toan: thu 16 huong x 3 quang (0,6 / 1,2 / 1,8 m), moi ung vien la da thuc bac 5 tu
     (p0, v0, a0) toi dung han; bo ung vien cach vat can dong / UAV khac < margin (ca chan troi du doan) hoac sat tuong; chon
     cho cach vat can dong + UAV khac XA nhat (tinh toi 1,2 m). c: he so theo tau (hang = bac), Tm: thoi gian bay. */
  bool evalClear(const Eigen::Vector3d& p0, const Eigen::Vector3d& v0, const Eigen::Vector3d& a0, const ros::Time& t0, double margin,
                 Eigen::Matrix<double, 6, 3>& c, double& Tm, double& d_treo, double& tuong);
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
  /* [M7 11/12] (a) Chong tre bo nham ke hoach ne vat can dong. late_min_: chi coi la tre khi tre > late_min_ (s) (nhieu lan
     BO chi tre 0,0005-0,02 s: nhay do gian thoi gian / khop bien, khong do tre). late_keep_dodge_: quy dao cu theo du doan
     sat vat can dong < dyn_post_margin_ ma ke hoach moi xa hon -> NHAN du tre. 0 / false = nhu cu. */
  double late_min_ = 0.0;
  bool   late_keep_dodge_ = false;
  /* [M7 11/12] (a) gioi han luc: chi GIU ke hoach ne khi buoc nhay luc ngang bo dieu khien phai tao luc chuyen,
     |kv*dv + m*da| (ngang), <= late_dodge_fmax_ N. 7 dot rung cot: > 3 N -> 10/10 lan nghieng > 25 do; 1,5-2 N -> 2/81.
     kv = vel_gain traj_server (3,4), m = khoi luong (0,98). <= 0 = khong gioi han (nhu (a) cu). */
  double late_dodge_fmax_ = -1.0, late_dodge_kv_ = 3.4, late_dodge_mass_ = 0.98;
  /* [M7 11/12] (d') Kiem tinh sau toi uu (staticOk, ho so tuong P3H / cuu tuong, kiem tuong moi ke hoach) chi xet
     static_check_T_ giay dau quy dao. Vi pham tinh o DUOI ke hoach (S0 rung cot: trung vi 3,7 s, ~0,7 s truoc diem cuoi,
     gan chan troi A* 4,5 m) khong bao gio duoc bay (0/123; ke hoach bi thay sau 0,15-1,3 s) nhung lam giam f_d / loai
     ung vien ne vat can dong (S1 nhe h9: cot cach 3,1 s -> f_d x0 -> va VC22). <= 0 = ca quy dao (nhu cu). */
  double static_check_T_ = -1.0;
  /* [M7 11/12] (b1) Khan cap, A* ha bien toi dyn_margin_em_ van that bai: thu them mot lan A* TAT vung bat dinh
     (tin du doan van toc deu) truoc khi roi ve bay quy dao cu da biet sap cham. false = nhu cu. */
  bool khan_bo_bd_ = false;
  /* [M7 12/12] (i) Giu trang thai dau khi gian thoi gian. reallocateTime (Fast-Planner goc) gian ca cac nhip nut dau khi
     ke hoach vi pham van toc / gia toc o doan dau -> van toc dau ke hoach moi con 65-83 % van toc lenh. Lap lai khan
     ~10 Hz cong don thanh "banh coc van toc" (c15s1dk3bf h15: 0,62 -> 0,25 m/s; h5: 0,55 -> 0,10): ca 3 lan cham VC
     cua S1 nhe. true = gian thoi gian nhung khong doi u_1..u_5 (chap nhan vi pham o doan dau); neu |a| lon nhat cua
     quy dao khi do > keep_start_amax_ (m/s2) thi dung lai cach goc. false = nhu cu. */
  bool   keep_start_      = false;
  double keep_start_amax_ = 4.0;
  /* [M7 15/12] (i) tran theo ngu canh: khi khan_cap_ bat (phep kiem 20 Hz bao quy dao dang bay sap cham, giu toi lan lap
     thanh cong dau tien) dung tran nay thay keep_start_amax_. Ly do: ke hoach mo dau chuoi ne khan can |a| 2,3-4,2 (tran 2,5
     chan -> banh coc quay lai, c15s1dk3bfi25 h7), con 13/15 ke hoach (i) gay nghieng > 25 do o tran 4,0 la khong khan.
     <= 0 = dung keep_start_amax_ cho moi truong hop (nhu cu). */
  double keep_start_amax_khan_ = -1.0;
  /* [M7b 07/12] true = khi f_F bat, KHONG tha diem cuoi (ENDPOINT mem lambda4 0,01) luc A* chua toi dich tam: giu 3 diem
     dieu khien cuoi o trang thai A* da tim (phia truoc). Ly do: kich ban khe hep, sau khe f_F (lambda 0,5) keo diem
     cuoi cua UAV dau lui ve phia hai UAV sau -> ca doi cho nhau, tien-lui toi het gio. false = nhu cu. */
  bool form_end_fixed_ = false;
  /* [M7 23/12 han che 15] true = khi khong ung vien giai lai nao dat bien (khoang ho vat can dong P3H / tuong that) ma f_F
     dang bat, thu them cung cac he so voi f_F TAT (BsplineOptimizer::setFormScale(0)). Ly do: cac ung vien cu chi doi f_d /
     lambda2 nen luc keo ve vi tri doi hinh bi chan van con -> planner bay ke hoach vi pham (c23s2es h34, h37; S1 c16 h5, h14).
     false = nhu cu. */
  bool form_off_rescue_ = false;
  /* [M7 26/12] cua ke hoach vi tri dang bay (do kinodynamicReplan luu): khoang cach tuong that nho nhat (1e9 = dat nguong /
     khong kiem), moc bat dau (de nhan ra quy dao phanh / cat canh thay no), luc luu, va luc du doan ma no da dung */
  double    plan_wall_ = 1e9, plan_made_t_ = -1.0, plan_pred_t_ = -1.0;
  ros::Time plan_start_;
  /* [M7 26/12] Doi hinh cho nhau: UAV di truoc UAV cham nhat (theo quang con lai toi cho rieng o dich) hon form_wait_lo_ (m)
     thi A* lap o toc do thap: giam tuyen tinh tu max_vel toi form_wait_vmin_ (m/s) khi di truoc >= form_wait_hi_. UAV cham nhat
     khong bao gio cham lai (khong ket cho nhau); khong dung han (UAV treo de bi vat can dong dam). Bo qua khi khan cap, khi bay
     thang se cach vat can dong < form_wait_dyn_ trong 2 s, khi con cach dich < form_wait_near_. Chi khi f_F bat. false = nhu cu. */
  bool            form_wait_ = false;
  double          form_wait_lo_ = 2.0, form_wait_hi_ = 4.0, form_wait_vmin_ = 0.6, form_wait_dyn_ = 0.35, form_wait_near_ = 3.0;
  Eigen::Vector3d form_goal_ = Eigen::Vector3d::Zero();   // dich that cua UAV nay (FSM dat truoc moi lan lap)
  double          formWaitSpeed(const Eigen::Vector3d& p, const Eigen::Vector3d& v, double t_abs);   // < 0 = khong cham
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