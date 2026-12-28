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



#ifndef _BSPLINE_OPTIMIZER_H_
#define _BSPLINE_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <plan_env/edt_environment.h>
#include <ros/ros.h>

// Gradient and elasitc band optimization

// Input: a signed distance field and a sequence of points
// Output: the optimized sequence of points
// The format of points: N x 3 matrix, each row is a point
namespace fast_planner {
class BsplineOptimizer {

public:
  static const int SMOOTHNESS;
  static const int DISTANCE;
  static const int FEASIBILITY;
  static const int ENDPOINT;
  static const int GUIDE;
  static const int WAYPOINTS;
  static const int DYNAMIC;   // [CD2 P3] f_d: khoang cach toi vat can dong theo thoi gian

  static const int GUIDE_PHASE;
  static const int NORMAL_PHASE;

  BsplineOptimizer() {}
  ~BsplineOptimizer() {}

  /* main API */
  void            setEnvironment(const EDTEnvironment::Ptr& env);
  void            setParam(ros::NodeHandle& nh);
  void            setDynStart(double t_abs) { dyn_start_t_ = t_abs; }   // [CD2 P3] thoi gian tuyet doi cua t = 0
  bool            formationOn() const { return lambda_form_ > 0.0 && !form_nb_.empty(); }   // [M7b 07/12] f_F dang bat
  const Eigen::Vector2d&              formSelf() const { return form_self_; }   // [M7 26/12 cho nhau]
  const std::vector<Eigen::Vector2d>& formNb() const { return form_nb_; }       // [M7 26/12 cho nhau]
  void            setDynScale(double s) { dyn_scale_ = s; }              // [CD2 P3] giam f_d khi pham khoang ho tinh
  void            setDistScale(double s) { dist_scale_ = s; }            // [CD2 26/11] tang lambda2 khi sat tuong that
  void            setFormScale(double s) { form_scale_ = s; }            // [M7 23/12 han che 15] 0 = tat f_F cho ung vien cuu
  double          lambdaDyn() const { return lambda9_; }
  Eigen::MatrixXd BsplineOptimizeTraj(const Eigen::MatrixXd& points, const double& ts,
                                      const int& cost_function, int max_num_id, int max_time_id);

  /* helper function */

  // required inputs
  void setControlPoints(const Eigen::MatrixXd& points);
  void setBsplineInterval(const double& ts);
  void setCostFunction(const int& cost_function);
  void setTerminateCond(const int& max_num_id, const int& max_time_id);

  // optional inputs
  void setGuidePath(const vector<Eigen::Vector3d>& guide_pt);
  void setWaypoints(const vector<Eigen::Vector3d>& waypts,
                    const vector<int>&             waypt_idx);  // N-2 constraints at most

  void optimize();

  Eigen::MatrixXd         getControlPoints();
  vector<Eigen::Vector3d> matrixToVectors(const Eigen::MatrixXd& ctrl_pts);

private:
  EDTEnvironment::Ptr edt_environment_;

  // main input
  Eigen::MatrixXd control_points_;     // B-spline control points, N x dim
  double          bspline_interval_;   // B-spline knot span
  Eigen::Vector3d end_pt_;             // end of the trajectory
  int             dim_;                // dimension of the B-spline
                                       //
  vector<Eigen::Vector3d> guide_pts_;  // geometric guiding path points, N-6
  vector<Eigen::Vector3d> waypoints_;  // waypts constraints
  vector<int>             waypt_idx_;  // waypts constraints index
                                       //
  int    max_num_id_, max_time_id_;    // stopping criteria
  int    cost_function_;               // used to determine objective function
  bool   dynamic_;                     // moving obstacles ?
  double start_time_;                  // global time for moving obstacles

  /* optimization parameters */
  int    order_;                  // bspline degree
  double lambda1_;                // jerk smoothness weight
  double lambda2_;                // distance weight
  double lambda3_;                // feasibility weight
  double lambda4_;                // end point weight
  double lambda5_;                // guide cost weight
  double lambda6_;                // visibility cost weight
  double lambda7_;                // waypoints cost weight
  double lambda8_;                // acc smoothness
                                  //
  double dist0_;                  // safe distance
  double max_vel_, max_acc_;      // dynamic limits
  double visib_min_;              // threshold of visibility
  double wnl_;                    //
  double dlmin_;                  //
                                  //
  int    algorithm1_;             // optimization algorithms for quadratic cost
  int    algorithm2_;             // optimization algorithms for general cost
  int    max_iteration_num_[4];   // stopping criteria that can be used
  double max_iteration_time_[4];  // stopping criteria that can be used

  /* intermediate variables */
  /* buffer for gradient of cost function, to avoid repeated allocation and
   * release of memory */
  vector<Eigen::Vector3d> g_q_;
  vector<Eigen::Vector3d> g_smoothness_;
  vector<Eigen::Vector3d> g_distance_;
  vector<Eigen::Vector3d> g_feasibility_;
  vector<Eigen::Vector3d> g_endpoint_;
  vector<Eigen::Vector3d> g_guide_;
  vector<Eigen::Vector3d> g_waypoints_;
  vector<Eigen::Vector3d> g_dyn_;   // [CD2 P3]
  /* [CD2 P3] f_d (chuyen tu nhanh luu-m4-m5-m6, M5/M6): lay mau DOC DUONG CONG moi dyn_sample_dt_ toi
     t_dyn_max_, phat (d - d0(t))^2 khi khoang cach CO DAU toi vat can du doan TAI t nho hon
     d0(t) = dist_dyn0_ + dyn_margin_rate_ * t. Du doan lay tu SDFMap (van toc khong doi + phan xa). */
  double lambda9_ = 0.0, dist_dyn0_ = 0.5, dyn_margin_rate_ = 0.0, t_dyn_max_ = 1.5, dyn_sample_dt_ = 0.1;
  double dyn_start_t_ = 0.0, dyn_scale_ = 1.0;
  double dist_scale_ = 1.0;   // [CD2 26/11] he so nhan lambda2 (khoang cach tinh)
  double form_scale_ = 1.0;   // [M7 23/12 han che 15] he so nhan lambda_form_: 1 = nhu cu, 0 = ung vien tat doi hinh (planner_manager)
  void calcDynCost(const vector<Eigen::Vector3d>& q, double& cost, vector<Eigen::Vector3d>& gradient);
  /* [Luan van - M7b] f_F GIU DOI HINH: lay mau doc duong cong nhu f_d (moi dyn_sample_dt_ toi t_dyn_max_), phat
     w_samp * ||(p_i(t) - p_j(t))_xy - (delta_i - delta_j)||^2 voi moi UAV hang xom j (vi tri lay tu quy dao no da
     phat, SDFMap::neighborAt). delta = do lech vi tri trong doi hinh so voi trong tam. Trong so lambda_form_
     (0 = tat = S0; > 0 co dinh = S1). Chi tinh trong lan toi uu co DYNAMIC (cung moc thoi gian dyn_start_t_). */
  double lambda_form_ = 0.0;
  Eigen::Vector2d form_self_ = Eigen::Vector2d::Zero();
  std::vector<Eigen::Vector2d> form_nb_;   // cung thu tu voi sdf_map/neighbors
  bool form_grad_check_ = false;           // kiem gradient bang sai phan so (vai lan dau)
  int  form_check_n_ = 0;
  bool debug_terms_ = false;               // [M7b 08/12 chan doan] in luc day theo x cua tung thanh phan sau moi lan toi uu chinh
  void logTerms(const Eigen::MatrixXd& ctrl_in);
  vector<Eigen::Vector3d> g_form_;
  void calcFormationCost(const vector<Eigen::Vector3d>& q, double& cost, vector<Eigen::Vector3d>& gradient);
  void checkFormationGrad();
  /* [Luan van - M7b S2] TRONG SO THICH NGHI: w = sigma(min(d_i, d_j)), d = khoang cach toi vat can gan nhat (TINH: ESDF;
     DONG: du doan P3, bo hang xom) tai vi tri cua UAV nay va cua hang xom o tung thoi diem mau. sigma: smoothstep tu 0
     (d <= form_d_lo_) toi 1 (d >= form_d_hi_). Tinh MOT LAN tu quy dao ban dau truoc moi luot toi uu va giu co dinh
     trong luot do (gradient khong co so hang dw/dp - cung gia dinh voi quy dao hang xom co dinh). form_adapt_ = false
     (S1): moi trong so = 1. */
  bool   form_adapt_ = false;
  double form_d_lo_ = 0.4, form_d_hi_ = 1.2;
  bool   form_static_only_ = false;   // [M7b 21/12] true = S2 chi dung ESDF (nhu lo trinh), bo khoang cach toi vat can dong
  /* [M7b 08/12 b2] true = trong so NHIN TRUOC: w tai moi mau = min cua w cac mau tu do toi het cua so (3 s) -> doi hinh
     nha ra NGAY khi lan hep xuat hien trong cua so, khong doi toi luc UAV vao toi noi. false = nhu cu (tung mau). */
  bool   form_lookahead_ = false;
  /* [M7b 08/12 hoi phuc] > 0 = PHUC HOI CO HAN: khoang ho dung tinh trong so khong duoc tang nhanh hon form_recover_rate_
     (m/s) ke tu cho hep vua qua: d_eff(t) = min(d(t), min_h [d_h + rate * (t - t_h)]) tren lich su khoang ho cua CHINH UAV
     nay (cac mau ke hoach da qua, giu 6 s) va cac mau truoc do trong cung ke hoach. Ly do: kich ban khe hep, vua ra khoi
     khe w nhay ve 1, f_F keo hai UAV sau dat ra y +-1 khi con o mep khe -> cat goc tuong (than-tuong 3-15 cm).
     <= 0 = nhu cu. */
  double form_recover_rate_ = -1.0;
  std::vector<std::pair<double, double>> form_hist_;   // (t tuyet doi, khoang ho cua UAV nay)
  std::vector<std::vector<double>> w_form_;   // [mau][hang xom]
  /* [M7 26/12] TRANH HUONG CO UAV: tai moi mau, cho doi hinh keo UAV ve p* = trung binh (trong so w) cua p_j + delta_i -
     delta_j. Doan thang p -> p* di ngang gan mot UAV khac (khoang cach ngang d, chi tinh khi dang lai gan no) thi moi
     trong so cua mau do nhan smoothstep((d - form_uav_lo_) / (form_uav_hi_ - form_uav_lo_)). Ly do: hai UAV doi ben khi ne
     roi bi doi hinh keo cat nhau (5 UAV S2 hat 11, cach 0,33 m). false = nhu cu. */
  bool   form_avoid_uav_ = false;
  double form_uav_lo_ = 0.8, form_uav_hi_ = 1.4;
  /* [M7 26/12] CHI MOT CHIEC NHUONG: chi xet UAV co so hieu NHO hon (hang xom thu k < form_rank_; form_nb_ xep theo so
     hieu tang dan, bo chinh no). Ca hai cung nhuong thi khong chiec nao ve cho (thu ep: e_F 1,97 -> 3,02 m). So hieu lay
     tu namespace /uav<i>; -1 = moi UAV deu nhuong. */
  int    form_rank_ = -1;
  void computeFormationWeights();

  int                 variable_num_;   // optimization variables
  int                 iter_num_;       // iteration of the solver
  std::vector<double> best_variable_;  //
  double              min_cost_;       //

  vector<Eigen::Vector3d> block_pts_;  // blocking points to compute visibility

  /* cost function */
  /* calculate each part of cost function with control points q as input */

  static double costFunction(const std::vector<double>& x, std::vector<double>& grad, void* func_data);
  void          combineCost(const std::vector<double>& x, vector<double>& grad, double& cost);

  // q contains all control points
  void calcSmoothnessCost(const vector<Eigen::Vector3d>& q, double& cost,
                          vector<Eigen::Vector3d>& gradient);
  void calcDistanceCost(const vector<Eigen::Vector3d>& q, double& cost,
                        vector<Eigen::Vector3d>& gradient);
  void calcFeasibilityCost(const vector<Eigen::Vector3d>& q, double& cost,
                           vector<Eigen::Vector3d>& gradient);
  void calcEndpointCost(const vector<Eigen::Vector3d>& q, double& cost,
                        vector<Eigen::Vector3d>& gradient);
  void calcGuideCost(const vector<Eigen::Vector3d>& q, double& cost, vector<Eigen::Vector3d>& gradient);
  void calcVisibilityCost(const vector<Eigen::Vector3d>& q, double& cost,
                          vector<Eigen::Vector3d>& gradient);
  void calcWaypointsCost(const vector<Eigen::Vector3d>& q, double& cost,
                         vector<Eigen::Vector3d>& gradient);
  void calcViewCost(const vector<Eigen::Vector3d>& q, double& cost, vector<Eigen::Vector3d>& gradient);
  bool isQuadratic();

  /* for benckmark evaluation only */
public:
  vector<double> vec_cost_;
  vector<double> vec_time_;
  ros::Time      time_start_;

  void getCostCurve(vector<double>& cost, vector<double>& time) {
    cost = vec_cost_;
    time = vec_time_;
  }

  typedef unique_ptr<BsplineOptimizer> Ptr;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace fast_planner
#endif