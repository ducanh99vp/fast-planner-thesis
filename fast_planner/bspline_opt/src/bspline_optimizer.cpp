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



#include "bspline_opt/bspline_optimizer.h"
#include <sstream>   // [Luan van - M7b] tach chuoi do lech doi hinh
#include <nlopt.hpp>
// using namespace std;

namespace fast_planner {

const int BsplineOptimizer::SMOOTHNESS  = (1 << 0);
const int BsplineOptimizer::DISTANCE    = (1 << 1);
const int BsplineOptimizer::FEASIBILITY = (1 << 2);
const int BsplineOptimizer::ENDPOINT    = (1 << 3);
const int BsplineOptimizer::GUIDE       = (1 << 4);
const int BsplineOptimizer::WAYPOINTS   = (1 << 6);
const int BsplineOptimizer::DYNAMIC     = (1 << 8);   // [CD2 P3]

const int BsplineOptimizer::GUIDE_PHASE = BsplineOptimizer::SMOOTHNESS | BsplineOptimizer::GUIDE;
const int BsplineOptimizer::NORMAL_PHASE =
    BsplineOptimizer::SMOOTHNESS | BsplineOptimizer::DISTANCE | BsplineOptimizer::FEASIBILITY;

void BsplineOptimizer::setParam(ros::NodeHandle& nh) {
  nh.param("optimization/lambda1", lambda1_, -1.0);
  nh.param("optimization/lambda2", lambda2_, -1.0);
  nh.param("optimization/lambda3", lambda3_, -1.0);
  nh.param("optimization/lambda4", lambda4_, -1.0);
  nh.param("optimization/lambda5", lambda5_, -1.0);
  nh.param("optimization/lambda6", lambda6_, -1.0);
  nh.param("optimization/lambda7", lambda7_, -1.0);
  nh.param("optimization/lambda8", lambda8_, -1.0);

  nh.param("optimization/dist0", dist0_, -1.0);
  nh.param("optimization/lambda9", lambda9_, 0.0);              // [CD2 P3] 0 = tat
  nh.param("optimization/dist_dyn0", dist_dyn0_, 0.5);          // [CD2 P3]
  nh.param("optimization/dyn_margin_rate", dyn_margin_rate_, 0.0);
  nh.param("optimization/t_dyn_max", t_dyn_max_, 1.5);          // [CD2 P3] diem hoa du doan ~1.75 s (M5)
  nh.param("optimization/dyn_sample_dt", dyn_sample_dt_, 0.1);
  nh.param("optimization/max_vel", max_vel_, -1.0);
  nh.param("optimization/max_acc", max_acc_, -1.0);
  nh.param("optimization/visib_min", visib_min_, -1.0);
  nh.param("optimization/dlmin", dlmin_, -1.0);
  nh.param("optimization/wnl", wnl_, -1.0);

  nh.param("optimization/max_iteration_num1", max_iteration_num_[0], -1);
  nh.param("optimization/max_iteration_num2", max_iteration_num_[1], -1);
  nh.param("optimization/max_iteration_num3", max_iteration_num_[2], -1);
  nh.param("optimization/max_iteration_num4", max_iteration_num_[3], -1);
  nh.param("optimization/max_iteration_time1", max_iteration_time_[0], -1.0);
  nh.param("optimization/max_iteration_time2", max_iteration_time_[1], -1.0);
  nh.param("optimization/max_iteration_time3", max_iteration_time_[2], -1.0);
  nh.param("optimization/max_iteration_time4", max_iteration_time_[3], -1.0);

  nh.param("optimization/algorithm1", algorithm1_, -1);
  nh.param("optimization/algorithm2", algorithm2_, -1);
  nh.param("optimization/order", order_, -1);

  /* [Luan van - M7b] giu doi hinh. form_self = "dx,dy" (vi tri cua UAV nay trong doi hinh so voi trong tam),
     form_nb = "dx,dy;dx,dy;..." cua cac hang xom, CUNG THU TU voi sdf_map/neighbors. lambda_form <= 0 = tat. */
  nh.param("optimization/lambda_form", lambda_form_, 0.0);
  nh.param("optimization/form_grad_check", form_grad_check_, false);
  nh.param("optimization/debug_terms", debug_terms_, false);   // [M7b 08/12 chan doan] false = nhu cu
  nh.param("optimization/form_adapt", form_adapt_, false);    // [Luan van - M7b S2]
  nh.param("optimization/form_d_lo", form_d_lo_, 0.4);
  nh.param("optimization/form_d_hi", form_d_hi_, 1.2);
  nh.param("optimization/form_static_only", form_static_only_, false);   // [M7b 21/12] false = nhu cu
  nh.param("optimization/form_lookahead", form_lookahead_, false);   // [M7b 08/12 b2] false = nhu cu
  nh.param("optimization/form_avoid_uav", form_avoid_uav_, false);   // [M7 26/12] false = nhu cu
  nh.param("optimization/form_uav_lo", form_uav_lo_, 0.8);
  nh.param("optimization/form_uav_hi", form_uav_hi_, 1.4);
  if (lambda_form_ > 0.0 && form_adapt_ && form_avoid_uav_)
    ROS_WARN("[M7 tranh UAV] tha doi hinh khi duong ve cho di ngang UAV khac: 0 (<= %.2f m) toi 1 (>= %.2f m)", form_uav_lo_, form_uav_hi_);
  {
    bool mot = false;
    nh.param("optimization/form_yield_one", mot, false);   // [M7 26/12] false = moi UAV deu nhuong
    int so = -1;
    if (mot && sscanf(ros::this_node::getNamespace().c_str(), "/uav%d", &so) == 1 && so >= 0) form_rank_ = so;
    if (mot && form_rank_ < 0) ROS_ERROR("[M7 tranh UAV] khong doc duoc so hieu tu namespace '%s' -> moi UAV deu nhuong", ros::this_node::getNamespace().c_str());
    if (form_avoid_uav_ && form_rank_ >= 0) ROS_WARN("[M7 tranh UAV] uav%d chi nhuong UAV so hieu nho hon", form_rank_);
  }
  nh.param("optimization/form_recover_rate", form_recover_rate_, -1.0);   // [M7b 08/12 hoi phuc] <= 0 = nhu cu
  if (lambda_form_ > 0.0 && form_adapt_)
    ROS_WARN("[M7b doi hinh] S2 trong so thich nghi: sigma tu 0 (d <= %.2f m) toi 1 (d >= %.2f m), d = min(tinh, dong)",
             form_d_lo_, form_d_hi_);
  if (lambda_form_ > 0.0 && form_adapt_ && form_static_only_)   // [M7b 21/12]
    ROS_WARN("[M7b doi hinh] S2 CHI ESDF: d = khoang cach toi vat can tinh, bo vat can dong");
  {
    std::string s_self, s_nb;
    nh.param("optimization/form_self", s_self, std::string(""));
    nh.param("optimization/form_nb", s_nb, std::string(""));
    double x, y;
    if (sscanf(s_self.c_str(), "%lf,%lf", &x, &y) == 2) form_self_ = Eigen::Vector2d(x, y);
    std::stringstream ss(s_nb);
    std::string item;
    while (std::getline(ss, item, ';'))
      if (sscanf(item.c_str(), "%lf,%lf", &x, &y) == 2) form_nb_.push_back(Eigen::Vector2d(x, y));
    if (lambda_form_ > 0.0)
      ROS_WARN("[M7b doi hinh] lambda_form = %.3f, vi tri (%.3f, %.3f), %lu hang xom", lambda_form_, form_self_(0),
               form_self_(1), (unsigned long)form_nb_.size());
  }
}

void BsplineOptimizer::setEnvironment(const EDTEnvironment::Ptr& env) {
  this->edt_environment_ = env;
}

void BsplineOptimizer::setControlPoints(const Eigen::MatrixXd& points) {
  control_points_ = points;
  dim_            = control_points_.cols();
}

void BsplineOptimizer::setBsplineInterval(const double& ts) { bspline_interval_ = ts; }

void BsplineOptimizer::setTerminateCond(const int& max_num_id, const int& max_time_id) {
  max_num_id_  = max_num_id;
  max_time_id_ = max_time_id;
}

void BsplineOptimizer::setCostFunction(const int& cost_code) {
  cost_function_ = cost_code;

  // print optimized cost function
  string cost_str;
  if (cost_function_ & SMOOTHNESS) cost_str += "smooth |";
  if (cost_function_ & DISTANCE) cost_str += " dist  |";
  if (cost_function_ & FEASIBILITY) cost_str += " feasi |";
  if (cost_function_ & ENDPOINT) cost_str += " endpt |";
  if (cost_function_ & GUIDE) cost_str += " guide |";
  if (cost_function_ & WAYPOINTS) cost_str += " waypt |";
  if (cost_function_ & DYNAMIC) cost_str += " dyn |";   // [CD2 P3]

  ROS_INFO_STREAM("cost func: " << cost_str);
}

void BsplineOptimizer::setGuidePath(const vector<Eigen::Vector3d>& guide_pt) { guide_pts_ = guide_pt; }

void BsplineOptimizer::setWaypoints(const vector<Eigen::Vector3d>& waypts,
                                    const vector<int>&             waypt_idx) {
  waypoints_ = waypts;
  waypt_idx_ = waypt_idx;
}

Eigen::MatrixXd BsplineOptimizer::BsplineOptimizeTraj(const Eigen::MatrixXd& points, const double& ts,
                                                      const int& cost_function, int max_num_id,
                                                      int max_time_id) {
  setControlPoints(points);
  setBsplineInterval(ts);
  setCostFunction(cost_function);
  setTerminateCond(max_num_id, max_time_id);

  optimize();
  return this->control_points_;
}

void BsplineOptimizer::optimize() {
  const Eigen::MatrixXd ctrl_in = control_points_;   // [M7b 08/12 chan doan]
  /* initialize solver */
  iter_num_        = 0;
  min_cost_        = std::numeric_limits<double>::max();
  const int pt_num = control_points_.rows();
  g_q_.resize(pt_num);
  g_smoothness_.resize(pt_num);
  g_distance_.resize(pt_num);
  g_dyn_.resize(pt_num);   // [CD2 P3]
  g_form_.resize(pt_num);  // [Luan van - M7b]
  w_form_.clear();         // [Luan van - M7b S2] trong so tinh lai cho luot toi uu nay
  if ((cost_function_ & DYNAMIC) && lambda_form_ > 0.0 && form_scale_ > 0.0 && form_adapt_ && !form_nb_.empty()) computeFormationWeights();   // [M7 23/12] ung vien tat doi hinh khong tinh w
  g_feasibility_.resize(pt_num);
  g_endpoint_.resize(pt_num);
  g_waypoints_.resize(pt_num);
  g_guide_.resize(pt_num);

  if (cost_function_ & ENDPOINT) {
    variable_num_ = dim_ * (pt_num - order_);
    // end position used for hard constraint
    end_pt_ = (1 / 6.0) *
        (control_points_.row(pt_num - 3) + 4 * control_points_.row(pt_num - 2) +
         control_points_.row(pt_num - 1));
  } else {
    variable_num_ = max(0, dim_ * (pt_num - 2 * order_)) ;
  }

  /* do optimization using NLopt slover */
  nlopt::opt opt(nlopt::algorithm(isQuadratic() ? algorithm1_ : algorithm2_), variable_num_);
  opt.set_min_objective(BsplineOptimizer::costFunction, this);
  opt.set_maxeval(max_iteration_num_[max_num_id_]);
  opt.set_maxtime(max_iteration_time_[max_time_id_]);
  opt.set_xtol_rel(1e-5);

  vector<double> q(variable_num_);
  for (int i = order_; i < pt_num; ++i) {
    if (!(cost_function_ & ENDPOINT) && i >= pt_num - order_) continue;
    for (int j = 0; j < dim_; j++) {
      q[dim_ * (i - order_) + j] = control_points_(i, j);
    }
  }

  if (dim_ != 1) {
    vector<double> lb(variable_num_), ub(variable_num_);
    const double   bound = 10.0;
    for (int i = 0; i < variable_num_; ++i) {
      lb[i] = q[i] - bound;
      ub[i] = q[i] + bound;
    }
    opt.set_lower_bounds(lb);
    opt.set_upper_bounds(ub);
  }

  try {
    // cout << fixed << setprecision(7);
    // vec_time_.clear();
    // vec_cost_.clear();
    // time_start_ = ros::Time::now();

    double        final_cost;
    nlopt::result result = opt.optimize(q, final_cost);

    /* retrieve the optimization result */
    // cout << "Min cost:" << min_cost_ << endl;
  } catch (std::exception& e) {
    ROS_WARN("[Optimization]: nlopt exception");
    cout << e.what() << endl;
  }

  for (int i = order_; i < control_points_.rows(); ++i) {
    if (!(cost_function_ & ENDPOINT) && i >= pt_num - order_) continue;
    for (int j = 0; j < dim_; j++) {
      control_points_(i, j) = best_variable_[dim_ * (i - order_) + j];
    }
  }

  if (!(cost_function_ & GUIDE)) ROS_INFO_STREAM("iter num: " << iter_num_);
  if (debug_terms_ && (cost_function_ & DYNAMIC) && !best_variable_.empty()) logTerms(ctrl_in);
}

/* [M7b 08/12 chan doan] Tai nghiem cuoi: voi tung thanh phan, tong lambda * dJ/dx tren cac diem dieu khien TU DO
   ma x cuoi < x diem dau - 0,3 (doan LUI). Gradient > 0 = thanh phan do day diem ve phia x NHO (lui). In kem x cua
   diem dieu khien ban dau (tu A*) va sau toi uu. Chi doc, khong doi nghiem. */
void BsplineOptimizer::logTerms(const Eigen::MatrixXd& ctrl_in) {
  std::vector<double> g;
  double f = 0.0;
  const int n = g_q_.size(), nfree = variable_num_ / dim_;
  double fs = 0, fd = 0, ff = 0, fdy = 0, ffo = 0;
  {  // gia tri tung thanh phan (mang gradient tam, khong dung)
    combineCost(best_variable_, g, f);
    vector<Eigen::Vector3d> tg(n);
    calcSmoothnessCost(g_q_, fs, tg); calcDistanceCost(g_q_, fd, tg); calcFeasibilityCost(g_q_, ff, tg);
    if (lambda9_ > 0.0) calcDynCost(g_q_, fdy, tg);
    if (lambda_form_ > 0.0 && !form_nb_.empty()) calcFormationCost(g_q_, ffo, tg);
  }
  combineCost(best_variable_, g, f);   // dien g_q_ va gradient tung thanh phan tai nghiem cuoi
  const double x0 = g_q_[0](0);
  std::vector<int> lui;
  for (int i = order_; i < order_ + nfree; ++i) if (g_q_[i](0) < x0 - 0.3) lui.push_back(i);
  auto tong = [&](const vector<Eigen::Vector3d>& gr, double w) { double s = 0; for (int i : lui) s += w * gr[i](0); return s; };
  const double wd = ((cost_function_ & DYNAMIC) && lambda9_ > 0.0 && dyn_scale_ > 0.0) ? lambda9_ * dyn_scale_ : 0.0;
  std::ostringstream xs, xi;
  xs.setf(std::ios::fixed); xs.precision(1); xi.setf(std::ios::fixed); xi.precision(1);
  for (int i = 0; i < n; ++i) { xs << g_q_[i](0) << " "; xi << ctrl_in(i, 0) << " "; }
  ROS_INFO("[chan doan] end %d | f: s %.3f d %.3f fe %.3f dyn %.4f form %.3f | doan lui %lu diem | luc x (>0 = lui): "
           "s %+.3f d %+.3f fe %+.3f dyn %+.3f form %+.3f end %+.3f",
           (cost_function_ & ENDPOINT) ? 1 : 0, lambda1_ * fs, lambda2_ * dist_scale_ * fd, lambda3_ * ff, wd * fdy,
           lambda_form_ * ffo, (unsigned long)lui.size(), tong(g_smoothness_, lambda1_), tong(g_distance_, lambda2_ * dist_scale_),
           tong(g_feasibility_, lambda3_), tong(g_dyn_, wd), tong(g_form_, lambda_form_),
           (cost_function_ & ENDPOINT) ? tong(g_endpoint_, lambda4_) : 0.0);
  ROS_INFO_STREAM("[chan doan] x ban dau: " << xi.str());
  ROS_INFO_STREAM("[chan doan] x sau toi uu: " << xs.str());
}

void BsplineOptimizer::calcSmoothnessCost(const vector<Eigen::Vector3d>& q, double& cost,
                                          vector<Eigen::Vector3d>& gradient) {
  cost = 0.0;
  Eigen::Vector3d zero(0, 0, 0);
  std::fill(gradient.begin(), gradient.end(), zero);
  Eigen::Vector3d jerk, temp_j;

  for (int i = 0; i < q.size() - order_; i++) {
    /* evaluate jerk */
    jerk = q[i + 3] - 3 * q[i + 2] + 3 * q[i + 1] - q[i];
    cost += jerk.squaredNorm();
    temp_j = 2.0 * jerk;
    /* jerk gradient */
    gradient[i + 0] += -temp_j;
    gradient[i + 1] += 3.0 * temp_j;
    gradient[i + 2] += -3.0 * temp_j;
    gradient[i + 3] += temp_j;
  }
}

/* [CD2 P3] f_d lay mau doc duong cong B-spline bac 3 deu. Tai t: s = t/ts, doan a = floor(s), co so
   b[0..3] (u = s - a), p = sum b[m] q[a+m]; gradient phan ve 4 diem dieu khien theo dung trong so
   (diem bi khoa van nhan nhung combineCost chi doc tu order_). w_samp = dt/ts: xap xi tich phan theo
   thoi gian, khong phu thuoc buoc lay mau (kiem chung o M6: sai so gradient 1.8e-9). */
void BsplineOptimizer::calcDynCost(const vector<Eigen::Vector3d>& q, double& cost,
                                   vector<Eigen::Vector3d>& gradient) {
  cost = 0.0;
  for (auto& g : gradient) g.setZero();
  const SDFMap::Ptr& mp = edt_environment_->sdf_map_;
  const int n_obs = mp->dynPredNum();
  if (n_obs == 0 || dyn_sample_dt_ <= 0.0) return;
  const double w_samp = dyn_sample_dt_ / bspline_interval_;
  const double t_cap  = std::min(t_dyn_max_, double(int(q.size()) - 4) * bspline_interval_);
  if (t_cap < 0.0) return;
  const int n_samp = int(std::floor(t_cap / dyn_sample_dt_)) + 1;
  for (int si = 0; si < n_samp; ++si) {
    const double t = double(si) * dyn_sample_dt_;
    const double s = t / bspline_interval_;
    const int    a = int(std::floor(s));
    const double u = s - double(a);
    if (a < 0 || a + 3 >= int(q.size())) continue;
    const double u2 = u * u, u3 = u2 * u;
    double b[4];
    b[0] = (1.0 - 3.0 * u + 3.0 * u2 - u3) / 6.0;
    b[1] = (4.0 - 6.0 * u2 + 3.0 * u3) / 6.0;
    b[2] = (1.0 + 3.0 * u + 3.0 * u2 - 3.0 * u3) / 6.0;
    b[3] = u3 / 6.0;
    const Eigen::Vector3d p = b[0] * q[a] + b[1] * q[a + 1] + b[2] * q[a + 2] + b[3] * q[a + 3];
    const double d0 = dist_dyn0_ + dyn_margin_rate_ * t;
    for (int k = 0; k < n_obs; ++k) {
      Eigen::Vector3d dg;
      const double dist = mp->dynPredDist(k, p, dyn_start_t_ + t, &dg);
      if (dist < d0) {
        cost += w_samp * (dist - d0) * (dist - d0);
        const Eigen::Vector3d g = 2.0 * w_samp * (dist - d0) * dg;
        for (int m = 0; m < 4; ++m) gradient[a + m] += b[m] * g;
      }
    }
  }
}

/* [Luan van - M7b] f_F: cung luoi lay mau va co so B-spline voi calcDynCost. Sai so cap e = (p - p_j)_xy - (delta_i -
   delta_j) chi theo mat phang ngang (doi hinh phang); dao ham theo p = 2 w_samp e (thanh phan z = 0), phan ve 4 diem
   dieu khien theo b[m]. Hang xom chua co quy dao -> bo qua. Quy dao hang xom coi la co dinh (gia dinh phi tap trung). */
void BsplineOptimizer::calcFormationCost(const vector<Eigen::Vector3d>& q, double& cost,
                                         vector<Eigen::Vector3d>& gradient) {
  cost = 0.0;
  for (auto& g : gradient) g.setZero();
  if (form_nb_.empty() || dyn_sample_dt_ <= 0.0) return;
  const SDFMap::Ptr& mp = edt_environment_->sdf_map_;
  const double w_samp = dyn_sample_dt_ / bspline_interval_;
  const double t_cap  = std::min(t_dyn_max_, double(int(q.size()) - 4) * bspline_interval_);
  if (t_cap < 0.0) return;
  const int n_samp = int(std::floor(t_cap / dyn_sample_dt_)) + 1;
  for (int si = 0; si < n_samp; ++si) {
    const double t = double(si) * dyn_sample_dt_;
    const double s = t / bspline_interval_;
    const int    a = int(std::floor(s));
    const double u = s - double(a);
    if (a < 0 || a + 3 >= int(q.size())) continue;
    const double u2 = u * u, u3 = u2 * u;
    double b[4];
    b[0] = (1.0 - 3.0 * u + 3.0 * u2 - u3) / 6.0;
    b[1] = (4.0 - 6.0 * u2 + 3.0 * u3) / 6.0;
    b[2] = (1.0 + 3.0 * u + 3.0 * u2 - 3.0 * u3) / 6.0;
    b[3] = u3 / 6.0;
    const Eigen::Vector3d p = b[0] * q[a] + b[1] * q[a + 1] + b[2] * q[a + 2] + b[3] * q[a + 3];
    for (size_t k = 0; k < form_nb_.size(); ++k) {
      Eigen::Vector3d pj;
      if (!mp->neighborAt((int)k, dyn_start_t_ + t, pj)) continue;
      const Eigen::Vector2d e = (p - pj).head<2>() - (form_self_ - form_nb_[k]);
      // [Luan van - M7b S2] trong so thich nghi (co dinh trong luot toi uu); S1 / chua tinh: 1
      const double wk = (si < (int)w_form_.size() && k < w_form_[si].size()) ? w_form_[si][k] : 1.0;
      cost += wk * w_samp * e.squaredNorm();
      const Eigen::Vector3d g(2.0 * wk * w_samp * e(0), 2.0 * wk * w_samp * e(1), 0.0);
      for (int m = 0; m < 4; ++m) gradient[a + m] += b[m] * g;
    }
  }
}

/* [Luan van - M7b S2] Trong so thich nghi cho tung (thoi diem mau, hang xom), tinh tu QUY DAO BAN DAU (control_points_
   truoc khi toi uu): d = min(ESDF tinh, khoang cach toi vat can dong du doan - bo hang xom) tai vi tri UAV nay VA tai vi
   tri hang xom; w = smoothstep((min(d_i, d_j) - d_lo) / (d_hi - d_lo)). Cung luoi mau voi calcFormationCost. */
void BsplineOptimizer::computeFormationWeights() {
  const SDFMap::Ptr& mp = edt_environment_->sdf_map_;
  const int n = control_points_.rows();
  if (n < 4 || dyn_sample_dt_ <= 0.0) return;
  const double t_cap = std::min(t_dyn_max_, double(n - 4) * bspline_interval_);
  if (t_cap < 0.0) return;
  const int n_samp = int(std::floor(t_cap / dyn_sample_dt_)) + 1;
  auto khoangCach = [&](const Eigen::Vector3d& x, double t_abs) {
    double d;
    Eigen::Vector3d g;
    edt_environment_->evaluateEDTWithGrad(x, -1.0, d, g);
    return form_static_only_ ? d : std::min(d, mp->dynPredMinDistObs(x, t_abs));   // [M7b 21/12] chi ESDF
  };
  auto sigma = [&](double d) {
    const double s = std::max(0.0, std::min(1.0, (d - form_d_lo_) / std::max(1e-6, form_d_hi_ - form_d_lo_)));
    return s * s * (3.0 - 2.0 * s);
  };
  w_form_.assign(n_samp, std::vector<double>(form_nb_.size(), 1.0));
  double tong = 0.0;
  int dem = 0;
  std::vector<double> d_own(n_samp, 1e9);   // [M7b 08/12 hoi phuc] khoang ho tho cua UAV nay tai tung mau
  int n_tha = 0;                            // [M7 26/12] so mau bi tha (duoi mot nua) vi UAV khac chan duong ve cho
  for (int si = 0; si < n_samp; ++si) {
    const double t = double(si) * dyn_sample_dt_;
    const double s = t / bspline_interval_;
    const int    a = int(std::floor(s));
    const double u = s - double(a);
    if (a < 0 || a + 3 >= n) continue;
    const double u2 = u * u, u3 = u2 * u;
    const double b0 = (1.0 - 3.0 * u + 3.0 * u2 - u3) / 6.0, b1 = (4.0 - 6.0 * u2 + 3.0 * u3) / 6.0;
    const double b2 = (1.0 + 3.0 * u + 3.0 * u2 - 3.0 * u3) / 6.0, b3 = u3 / 6.0;
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    for (int j = 0; j < std::min(3, (int)control_points_.cols()); ++j)
      p(j) = b0 * control_points_(a, j) + b1 * control_points_(a + 1, j) + b2 * control_points_(a + 2, j) + b3 * control_points_(a + 3, j);
    double di = khoangCach(p, dyn_start_t_ + t);
    if (form_recover_rate_ > 0.0) {   // [M7b 08/12 hoi phuc]
      const double tho = di, ta = dyn_start_t_ + t;
      for (const auto& h : form_hist_)
        if (h.first < dyn_start_t_ - 1e-6) di = std::min(di, h.second + form_recover_rate_ * (ta - h.first));
      for (int sj = 0; sj < si; ++sj)
        if (d_own[sj] < 1e8) di = std::min(di, d_own[sj] + form_recover_rate_ * (t - double(sj) * dyn_sample_dt_));
      d_own[si] = tho;
    }
    for (size_t k = 0; k < form_nb_.size(); ++k) {
      Eigen::Vector3d pj;
      double dj = 1e9;
      if (mp->neighborAt((int)k, dyn_start_t_ + t, pj)) dj = khoangCach(pj, dyn_start_t_ + t);
      w_form_[si][k] = sigma(std::min(di, dj));
      tong += w_form_[si][k];
      ++dem;
    }
    if (form_avoid_uav_) {   // [M7 26/12] co UAV khac tren duong tu p ve cho trong doi hinh thi tha
      Eigen::Vector2d v = Eigen::Vector2d::Zero();
      double          sw = 0.0, d_uav = 1e9;
      std::vector<Eigen::Vector2d> r;   // vi tri hang xom so voi p
      std::vector<bool>            nhuong;   // [M7 26/12] co phai nhuong hang xom nay khong
      for (size_t k = 0; k < form_nb_.size(); ++k) {
        Eigen::Vector3d pj;
        if (!mp->neighborAt((int)k, dyn_start_t_ + t, pj)) continue;
        r.push_back((pj - p).head<2>());
        nhuong.push_back(form_rank_ < 0 || (int)k < form_rank_);
        v += w_form_[si][k] * (r.back() + form_self_ - form_nb_[k]);
        sw += w_form_[si][k];
      }
      if (sw > 0.05) v /= sw;
      const double L2 = v.squaredNorm();
      if (sw > 0.05 && L2 > 0.04)   // con cach cho > 0,2 m
        for (size_t m = 0; m < r.size(); ++m) {
          const double u = std::min(1.0, r[m].dot(v) / L2);
          if (nhuong[m] && u > 0.0) d_uav = std::min(d_uav, (r[m] - u * v).norm());
        }
      const double s = std::max(0.0, std::min(1.0, (d_uav - form_uav_lo_) / std::max(1e-6, form_uav_hi_ - form_uav_lo_)));
      const double wu = s * s * (3.0 - 2.0 * s);
      if (wu < 1.0)
        for (size_t k = 0; k < form_nb_.size(); ++k) { tong -= (1.0 - wu) * w_form_[si][k]; w_form_[si][k] *= wu; }
      if (wu < 0.5) ++n_tha;
    }
  }
  if (form_recover_rate_ > 0.0) {   // [M7b 08/12 hoi phuc] cap nhat lich su: bo phan bi ke hoach nay thay the + qua 6 s
    std::vector<std::pair<double, double>> moi;
    for (const auto& h : form_hist_)
      if (h.first < dyn_start_t_ - 1e-6 && h.first > dyn_start_t_ - 6.0) moi.push_back(h);
    for (int si = 0; si < n_samp; ++si)
      if (d_own[si] < 1e8) moi.emplace_back(dyn_start_t_ + double(si) * dyn_sample_dt_, d_own[si]);
    form_hist_.swap(moi);
  }
  if (form_lookahead_ && n_samp > 1) {   // [M7b 08/12 b2] min tu mau nay toi cuoi cua so (cac mau bo qua giu 1)
    tong = 0.0;
    for (size_t k = 0; k < form_nb_.size(); ++k)
      for (int si = n_samp - 2; si >= 0; --si) w_form_[si][k] = std::min(w_form_[si][k], w_form_[si + 1][k]);
    for (int si = 0; si < n_samp; ++si) for (size_t k = 0; k < form_nb_.size(); ++k) tong += w_form_[si][k];
    dem = n_samp * (int)form_nb_.size();
  }
  ROS_INFO_THROTTLE(1.0, "[M7b S2] trong so doi hinh trung binh %.2f (%d mau)", dem ? tong / dem : 1.0, dem);
  if (n_tha > 0) ROS_INFO_THROTTLE(0.5, "[M7 tranh UAV] tha doi hinh o %d / %d mau (UAV khac tren duong ve cho)", n_tha, n_samp);
}

/* [Luan van - M7b] Kiem gradient f_F bang sai phan trung tam (h = 1e-6) tren cac diem dieu khien dang toi uu; in sai
   so tuyet doi lon nhat so voi gradient giai tich. Chi chay vai lan dau khi optimization/form_grad_check = true. */
void BsplineOptimizer::checkFormationGrad() {
  double f0;
  calcFormationCost(g_q_, f0, g_form_);
  if (f0 <= 0.0) return;
  const vector<Eigen::Vector3d> g_an = g_form_;
  vector<Eigen::Vector3d> q = g_q_, tmp(g_q_.size());
  const double h = 1e-6;
  double err = 0.0, gmax = 0.0;
  for (int i = order_; i < order_ + variable_num_ / dim_; ++i)
    for (int j = 0; j < dim_; ++j) {
      double fp, fm;
      q[i](j) += h;  calcFormationCost(q, fp, tmp);
      q[i](j) -= 2 * h; calcFormationCost(q, fm, tmp);
      q[i](j) += h;
      err  = std::max(err, std::abs((fp - fm) / (2 * h) - g_an[i](j)));
      gmax = std::max(gmax, std::abs(g_an[i](j)));
    }
  g_form_ = g_an;
  ++form_check_n_;
  ROS_WARN("[M7b doi hinh] kiem gradient f_F lan %d: f = %.4f, |g| max = %.4e, sai so tuyet doi max = %.3e", form_check_n_, f0,
           gmax, err);
}

void BsplineOptimizer::calcDistanceCost(const vector<Eigen::Vector3d>& q, double& cost,
                                        vector<Eigen::Vector3d>& gradient) {
  cost = 0.0;
  Eigen::Vector3d zero(0, 0, 0);
  std::fill(gradient.begin(), gradient.end(), zero);

  double          dist;
  Eigen::Vector3d dist_grad, g_zero(0, 0, 0);

  int end_idx = (cost_function_ & ENDPOINT) ? q.size() : q.size() - order_;

  for (int i = order_; i < end_idx; i++) {
    edt_environment_->evaluateEDTWithGrad(q[i], -1.0, dist, dist_grad);
    if (dist_grad.norm() > 1e-4) dist_grad.normalize();

    if (dist < dist0_) {
      cost += pow(dist - dist0_, 2);
      gradient[i] += 2.0 * (dist - dist0_) * dist_grad;
    }
  }
}

void BsplineOptimizer::calcFeasibilityCost(const vector<Eigen::Vector3d>& q, double& cost,
                                           vector<Eigen::Vector3d>& gradient) {
  cost = 0.0;
  Eigen::Vector3d zero(0, 0, 0);
  std::fill(gradient.begin(), gradient.end(), zero);

  /* abbreviation */
  double ts, vm2, am2, ts_inv2, ts_inv4;
  vm2 = max_vel_ * max_vel_;
  am2 = max_acc_ * max_acc_;

  ts      = bspline_interval_;
  ts_inv2 = 1 / ts / ts;
  ts_inv4 = ts_inv2 * ts_inv2;

  /* velocity feasibility */
  for (int i = 0; i < q.size() - 1; i++) {
    Eigen::Vector3d vi = q[i + 1] - q[i];

    for (int j = 0; j < 3; j++) {
      double vd = vi(j) * vi(j) * ts_inv2 - vm2;
      if (vd > 0.0) {
        cost += pow(vd, 2);

        double temp_v = 4.0 * vd * ts_inv2;
        gradient[i + 0](j) += -temp_v * vi(j);
        gradient[i + 1](j) += temp_v * vi(j);
      }
    }
  }

  /* acceleration feasibility */
  for (int i = 0; i < q.size() - 2; i++) {
    Eigen::Vector3d ai = q[i + 2] - 2 * q[i + 1] + q[i];

    for (int j = 0; j < 3; j++) {
      double ad = ai(j) * ai(j) * ts_inv4 - am2;
      if (ad > 0.0) {
        cost += pow(ad, 2);

        double temp_a = 4.0 * ad * ts_inv4;
        gradient[i + 0](j) += temp_a * ai(j);
        gradient[i + 1](j) += -2 * temp_a * ai(j);
        gradient[i + 2](j) += temp_a * ai(j);
      }
    }
  }
}

void BsplineOptimizer::calcEndpointCost(const vector<Eigen::Vector3d>& q, double& cost,
                                        vector<Eigen::Vector3d>& gradient) {
  cost = 0.0;
  Eigen::Vector3d zero(0, 0, 0);
  std::fill(gradient.begin(), gradient.end(), zero);

  // zero cost and gradient in hard constraints
  Eigen::Vector3d q_3, q_2, q_1, dq;
  q_3 = q[q.size() - 3];
  q_2 = q[q.size() - 2];
  q_1 = q[q.size() - 1];

  dq = 1 / 6.0 * (q_3 + 4 * q_2 + q_1) - end_pt_;
  cost += dq.squaredNorm();

  gradient[q.size() - 3] += 2 * dq * (1 / 6.0);
  gradient[q.size() - 2] += 2 * dq * (4 / 6.0);
  gradient[q.size() - 1] += 2 * dq * (1 / 6.0);
}

void BsplineOptimizer::calcWaypointsCost(const vector<Eigen::Vector3d>& q, double& cost,
                                         vector<Eigen::Vector3d>& gradient) {
  cost = 0.0;
  Eigen::Vector3d zero(0, 0, 0);
  std::fill(gradient.begin(), gradient.end(), zero);

  Eigen::Vector3d q1, q2, q3, dq;

  // for (auto wp : waypoints_) {
  for (int i = 0; i < waypoints_.size(); ++i) {
    Eigen::Vector3d waypt = waypoints_[i];
    int             idx   = waypt_idx_[i];

    q1 = q[idx];
    q2 = q[idx + 1];
    q3 = q[idx + 2];

    dq = 1 / 6.0 * (q1 + 4 * q2 + q3) - waypt;
    cost += dq.squaredNorm();

    gradient[idx] += dq * (2.0 / 6.0);      // 2*dq*(1/6)
    gradient[idx + 1] += dq * (8.0 / 6.0);  // 2*dq*(4/6)
    gradient[idx + 2] += dq * (2.0 / 6.0);
  }
}

/* use the uniformly sampled points on a geomertic path to guide the
 * trajectory. For each control points to be optimized, it is assigned a
 * guiding point on the path and the distance between them is penalized */
void BsplineOptimizer::calcGuideCost(const vector<Eigen::Vector3d>& q, double& cost,
                                     vector<Eigen::Vector3d>& gradient) {
  cost = 0.0;
  Eigen::Vector3d zero(0, 0, 0);
  std::fill(gradient.begin(), gradient.end(), zero);

  int end_idx = q.size() - order_;

  for (int i = order_; i < end_idx; i++) {
    Eigen::Vector3d gpt = guide_pts_[i - order_];
    cost += (q[i] - gpt).squaredNorm();
    gradient[i] += 2 * (q[i] - gpt);
  }
}

void BsplineOptimizer::combineCost(const std::vector<double>& x, std::vector<double>& grad,
                                   double& f_combine) {
  /* convert the NLopt format vector to control points. */

  // This solver can support 1D-3D B-spline optimization, but we use Vector3d to store each control point
  // For 1D case, the second and third elements are zero, and similar for the 2D case.
  for (int i = 0; i < order_; i++) {
    for (int j = 0; j < dim_; ++j) {
      g_q_[i][j] = control_points_(i, j);
    }
    for (int j = dim_; j < 3; ++j) {
      g_q_[i][j] = 0.0;
    }
  }

  for (int i = 0; i < variable_num_ / dim_; i++) {
    for (int j = 0; j < dim_; ++j) {
      g_q_[i + order_][j] = x[dim_ * i + j];
    }
    for (int j = dim_; j < 3; ++j) {
      g_q_[i + order_][j] = 0.0;
    }
  }

  if (!(cost_function_ & ENDPOINT)) {
    for (int i = 0; i < order_; i++) {

      for (int j = 0; j < dim_; ++j) {
        g_q_[order_ + variable_num_ / dim_ + i][j] =
            control_points_(control_points_.rows() - order_ + i, j);
      }
      for (int j = dim_; j < 3; ++j) {
        g_q_[order_ + variable_num_ / dim_ + i][j] = 0.0;
      }
    }
  }

  f_combine = 0.0;
  grad.resize(variable_num_);
  fill(grad.begin(), grad.end(), 0.0);

  /*  evaluate costs and their gradient  */
  double f_smoothness, f_distance, f_feasibility, f_endpoint, f_guide, f_waypoints;
  f_smoothness = f_distance = f_feasibility = f_endpoint = f_guide = f_waypoints = 0.0;

  if (cost_function_ & SMOOTHNESS) {
    calcSmoothnessCost(g_q_, f_smoothness, g_smoothness_);
    f_combine += lambda1_ * f_smoothness;
    for (int i = 0; i < variable_num_ / dim_; i++)
      for (int j = 0; j < dim_; j++) grad[dim_ * i + j] += lambda1_ * g_smoothness_[i + order_](j);
  }
  if (cost_function_ & DISTANCE) {
    calcDistanceCost(g_q_, f_distance, g_distance_);
    f_combine += lambda2_ * dist_scale_ * f_distance;   // [CD2 26/11] dist_scale_ = 1 nhu goc
    for (int i = 0; i < variable_num_ / dim_; i++)
      for (int j = 0; j < dim_; j++) grad[dim_ * i + j] += lambda2_ * dist_scale_ * g_distance_[i + order_](j);
  }
  if (cost_function_ & FEASIBILITY) {
    calcFeasibilityCost(g_q_, f_feasibility, g_feasibility_);
    f_combine += lambda3_ * f_feasibility;
    for (int i = 0; i < variable_num_ / dim_; i++)
      for (int j = 0; j < dim_; j++) grad[dim_ * i + j] += lambda3_ * g_feasibility_[i + order_](j);
  }
  if (cost_function_ & ENDPOINT) {
    calcEndpointCost(g_q_, f_endpoint, g_endpoint_);
    f_combine += lambda4_ * f_endpoint;
    for (int i = 0; i < variable_num_ / dim_; i++)
      for (int j = 0; j < dim_; j++) grad[dim_ * i + j] += lambda4_ * g_endpoint_[i + order_](j);
  }
  if (cost_function_ & GUIDE) {
    calcGuideCost(g_q_, f_guide, g_guide_);
    f_combine += lambda5_ * f_guide;
    for (int i = 0; i < variable_num_ / dim_; i++)
      for (int j = 0; j < dim_; j++) grad[dim_ * i + j] += lambda5_ * g_guide_[i + order_](j);
  }
  if (cost_function_ & WAYPOINTS) {
    calcWaypointsCost(g_q_, f_waypoints, g_waypoints_);
    f_combine += lambda7_ * f_waypoints;
    for (int i = 0; i < variable_num_ / dim_; i++)
      for (int j = 0; j < dim_; j++) grad[dim_ * i + j] += lambda7_ * g_waypoints_[i + order_](j);
  }
  if ((cost_function_ & DYNAMIC) && lambda9_ > 0.0 && dyn_scale_ > 0.0) {   // [CD2 P3]
    double f_dyn = 0.0;
    calcDynCost(g_q_, f_dyn, g_dyn_);
    const double w = lambda9_ * dyn_scale_;
    f_combine += w * f_dyn;
    for (int i = 0; i < variable_num_ / dim_; i++)
      for (int j = 0; j < dim_; j++) grad[dim_ * i + j] += w * g_dyn_[i + order_](j);
  }
  if ((cost_function_ & DYNAMIC) && lambda_form_ > 0.0 && form_scale_ > 0.0 && !form_nb_.empty()) {   // [Luan van - M7b] giu doi hinh; [M7 23/12] form_scale_ 0 = tat
    if (form_grad_check_ && form_check_n_ < 3) checkFormationGrad();
    double f_form = 0.0;
    calcFormationCost(g_q_, f_form, g_form_);
    f_combine += lambda_form_ * form_scale_ * f_form;   // [M7 23/12] form_scale_ = 1 nhu cu
    for (int i = 0; i < variable_num_ / dim_; i++)
      for (int j = 0; j < dim_; j++) grad[dim_ * i + j] += lambda_form_ * form_scale_ * g_form_[i + order_](j);
  }
  /*  print cost  */
  // if ((cost_function_ & WAYPOINTS) && iter_num_ % 10 == 0) {
  //   cout << iter_num_ << ", total: " << f_combine << ", acc: " << lambda8_ * f_view
  //        << ", waypt: " << lambda7_ * f_waypoints << endl;
  // }

  // if (optimization_phase_ == SECOND_PHASE) {
  //  << ", smooth: " << lambda1_ * f_smoothness
  //  << " , dist:" << lambda2_ * f_distance
  //  << ", fea: " << lambda3_ * f_feasibility << endl;
  // << ", end: " << lambda4_ * f_endpoint
  // << ", guide: " << lambda5_ * f_guide
  // }
}

double BsplineOptimizer::costFunction(const std::vector<double>& x, std::vector<double>& grad,
                                      void* func_data) {
  BsplineOptimizer* opt = reinterpret_cast<BsplineOptimizer*>(func_data);
  double            cost;
  opt->combineCost(x, grad, cost);
  opt->iter_num_++;

  /* save the min cost result */
  if (cost < opt->min_cost_) {
    opt->min_cost_      = cost;
    opt->best_variable_ = x;
  }
  return cost;

  // /* evaluation */
  // ros::Time te1 = ros::Time::now();
  // double time_now = (te1 - opt->time_start_).toSec();
  // opt->vec_time_.push_back(time_now);
  // if (opt->vec_cost_.size() == 0)
  // {
  //   opt->vec_cost_.push_back(f_combine);
  // }
  // else if (opt->vec_cost_.back() > f_combine)
  // {
  //   opt->vec_cost_.push_back(f_combine);
  // }
  // else
  // {
  //   opt->vec_cost_.push_back(opt->vec_cost_.back());
  // }
}

vector<Eigen::Vector3d> BsplineOptimizer::matrixToVectors(const Eigen::MatrixXd& ctrl_pts) {
  vector<Eigen::Vector3d> ctrl_q;
  for (int i = 0; i < ctrl_pts.rows(); ++i) {
    ctrl_q.push_back(ctrl_pts.row(i));
  }
  return ctrl_q;
}

Eigen::MatrixXd BsplineOptimizer::getControlPoints() { return this->control_points_; }

bool BsplineOptimizer::isQuadratic() {
  if (cost_function_ == GUIDE_PHASE) {
    return true;
  } else if (cost_function_ == (SMOOTHNESS | WAYPOINTS)) {
    return true;
  }
  return false;
}

}  // namespace fast_planner