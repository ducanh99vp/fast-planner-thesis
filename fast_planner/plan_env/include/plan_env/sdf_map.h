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



#ifndef _SDF_MAP_H
#define _SDF_MAP_H

#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>
#include <random>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>   // [Luan van - M7a] quy dao UAV hang xom
#include <queue>
#include <ros/ros.h>
#include <tuple>
#include <map>             // [CD2] P2
#include <unordered_set>   // [CD2] P2
#include <visualization_msgs/Marker.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>

#include <plan_env/raycast.h>

#define logit(x) (log((x) / (1 - (x))))

using namespace std;

// voxel hashing
template <typename T>
struct matrix_hash : std::unary_function<T, size_t> {
  std::size_t operator()(T const& matrix) const {
    size_t seed = 0;
    for (size_t i = 0; i < matrix.size(); ++i) {
      auto elem = *(matrix.data() + i);
      seed ^= std::hash<typename T::Scalar>()(elem) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }
    return seed;
  }
};

// constant parameters

struct MappingParameters {

  /* map properties */
  Eigen::Vector3d map_origin_, map_size_;
  Eigen::Vector3d map_min_boundary_, map_max_boundary_;  // map range in pos
  Eigen::Vector3i map_voxel_num_;                        // map range in index
  Eigen::Vector3i map_min_idx_, map_max_idx_;
  Eigen::Vector3d local_update_range_;
  double resolution_, resolution_inv_;
  double obstacles_inflation_;
  string frame_id_;
  int pose_type_;
  string map_input_;  // 1: pose+depth; 2: odom + cloud

  /* camera parameters */
  double cx_, cy_, fx_, fy_;

  /* depth image projection filtering */
  double depth_filter_maxdist_, depth_filter_mindist_, depth_filter_tolerance_;
  int depth_filter_margin_;
  bool use_depth_filter_;
  double k_depth_scaling_factor_;
  int skip_pixel_;

  /* raycasting */
  double p_hit_, p_miss_, p_min_, p_max_, p_occ_;  // occupancy probability
  double prob_hit_log_, prob_miss_log_, clamp_min_log_, clamp_max_log_,
      min_occupancy_log_;                   // logit of occupancy probability
  double min_ray_length_, max_ray_length_;  // range of doing raycasting

  /* local map update and clear */
  double local_bound_inflate_;
  int local_map_margin_;

  /* visualization and computation time display */
  double esdf_slice_height_, visualization_truncate_height_, virtual_ceil_height_, ground_height_;
  double virtual_floor_height_;   // [CD2] san ao, doi xung voi tran ao
  /* [M7 16/12] virtual_floor_global_ = true: san ao co o MOI noi khi DOC ban do (getDistance, getInflateOccupancy,
     nearRealOccupied), khong chi trong hop da ve. virtual_floor_id_ = chi so z cua lop san tren cung; -1 = tat. */
  bool virtual_floor_global_ = false;
  int  virtual_floor_id_     = -1;
  double dyn_sweep_T_;           // [CD2] P2: chan troi vet quet (s); < 0 = tat
  double dyn_sweep_inflate_;     // [CD2] P2: no them quanh vat can dong (m)
  /* [M7 24/12] true: than vat can cham vat can tinh xet MOI do cao cua than (day..dinh) nhu hitStatic cua obj_generator.
     false = nhu cu: chi lat ngang qua tam -> vong / dam lech tam bi bo sot (5 UAV S0 h9: vong nho ra o z 0,5-1,1 m, lat
     1,5 m trong -> du doan di thang 1,6 m, that doi lai vao UAV). */
  bool dyn_static_full_ = false;
  bool dyn_reflect_;             // [CD2 25/10] du doan biet tuong: duong du doan cham vat can tinh thi phan xa
  double dyn_pred_T_;            // [CD2 P3] chan troi bo dem du doan theo thoi gian (s); <= 0 = tat
  bool   empty_cloud_pred_ = false;   // [M7b 08/12] true = khong co dam may (khong thay gi trong 5 m) VAN lam moi du doan (timer ESDF)
                                      // vat can dong + hang xom; false = nhu cu (return som -> du doan dong bang)
  bool dyn_pred_pair_;           // [CD2 P3 26/10] du doan hai vat can dong dung nhau -> ca hai dao chieu
  double dyn_unc_acc_;           // [CD2 13/11 huong 1] gia toc lon nhat gia dinh cua vat can (m/s^2); <= 0 = tat
  double dyn_unc_max_;           // [CD2 13/11 huong 1] tran cua vung bat dinh moi phia (m)
  bool dyn_reflect_both_;        // [CD2 17/11 buoc 2] du doan phan xa thi GIU CA nhanh di thang (vat can dang re co the khong cham)
  bool dyn_unc_iso_;             // [CD2 17/11 buoc 2] true = vung bat dinh hinh TRON ban kinh e (moi huong nam ngang)
  bool dyn_on_ground_;           // [M7 15/12] true = vat can dong co day cham san (<= 0,1 m) khong co khe ben duoi (dynPredDist)
  double dyn_bound_x_, dyn_bound_y_;   // [CD2 23/11] bien vung vat can cua obj_generator (nua be rong, m); <= 0 = du doan khong biet bien
  bool dyn_ct_;                  // [CD2 25/11] them nhanh du doan RE TIEP: vat can dang re thi giu toc do re hien tai
  double dyn_ct_wmin_;           // [CD2 25/11] toc do re toi thieu de tinh la dang re (rad/s)
  double dyn_ct_turn_;           // [CD2 25/11] goc re toi da cua nhanh re tiep (rad)
  double dyn_ct_wjump_;          // [CD2 25/11] huong doi nhanh hon muc nay (rad/s) = bat lai, khong phai re
  double dyn_ct_range_;          // [CD2 25/11 A] chi vat can cach UAV (ngang) <= muc nay moi co nhanh re tiep (m); <= 0 = moi vat can
  bool dyn_ct_global_;           // [CD2 25/11 A] false = A* duong toan cuc bo qua cac muc re tiep
  double nb_radius_, nb_half_h_; // [Luan van - M7a] UAV hang xom = tru ban kinh nb_radius_, nua chieu cao nb_half_h_ (m)
  bool keep_memory_;             // [CD1] ban do co tri nho: khong xoa vat can tinh da thay
  bool show_esdf_time_, show_occ_time_;

  /* active mapping */
  double unknown_flag_;
};

// intermediate mapping data for fusion, esdf

struct MappingData {
  // main map data, occupancy of each voxel and Euclidean distance

  std::vector<double> occupancy_buffer_;
  std::vector<char> occupancy_buffer_neg;
  std::vector<char> occupancy_buffer_inflate_;
  std::vector<char> dyn_only_buffer_;   // [CD2] o bi chiem CHI boi vet quet vat can dong
  std::vector<char> occupancy_buffer_raw_;   // [CD2 09/11] o chua diem cua dam may (CHUA phinh)
  std::vector<Eigen::Vector3i> dyn_marked_;   // [CD1] o vet quet da ve chu ky truoc (xoa khi giu tri nho)
  std::vector<double> distance_buffer_;
  std::vector<double> distance_buffer_neg_;
  std::vector<double> distance_buffer_all_;
  std::vector<double> tmp_buffer1_;
  std::vector<double> tmp_buffer2_;

  // camera position and pose data

  Eigen::Vector3d camera_pos_, last_camera_pos_;
  Eigen::Quaterniond camera_q_, last_camera_q_;

  // depth image data

  cv::Mat depth_image_, last_depth_image_;
  int image_cnt_;

  // flags of map state

  bool occ_need_update_, local_updated_, esdf_need_update_;
  bool has_first_depth_;
  bool has_odom_, has_cloud_;

  // depth image projected point cloud

  vector<Eigen::Vector3d> proj_points_;
  int proj_points_cnt;

  // flag buffers for speeding up raycasting

  vector<short> count_hit_, count_hit_and_miss_;
  vector<char> flag_traverse_, flag_rayend_;
  char raycast_num_;
  queue<Eigen::Vector3i> cache_voxel_;

  // range of updating ESDF

  Eigen::Vector3i local_bound_min_, local_bound_max_;

  // computation time

  double fuse_time_, esdf_time_, max_fuse_time_, max_esdf_time_;
  int update_num_;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class SDFMap {
public:
  SDFMap() {}
  ~SDFMap() {}

  enum { POSE_STAMPED = 1, ODOMETRY = 2, INVALID_IDX = -10000 };

  // occupancy map management
  void resetBuffer();
  void resetBuffer(Eigen::Vector3d min, Eigen::Vector3d max);

  inline void posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id);
  inline void indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos);
  inline int toAddress(const Eigen::Vector3i& id);
  inline int toAddress(int& x, int& y, int& z);
  inline bool isInMap(const Eigen::Vector3d& pos);
  inline bool isInMap(const Eigen::Vector3i& idx);

  inline void setOccupancy(Eigen::Vector3d pos, double occ = 1);
  inline void setOccupied(Eigen::Vector3d pos);
  inline int getOccupancy(Eigen::Vector3d pos);
  inline int getOccupancy(Eigen::Vector3i id);
  inline int getInflateOccupancy(Eigen::Vector3d pos);
  inline int getDynOnly(const Eigen::Vector3d& pos);   // [CD2] 1 = chi do vet quet
  bool nearRealOccupied(const Eigen::Vector3d& pos, double r);   // [CD2] co o vat can THAT trong ban kinh r?
  /* [CD2 P3] Du doan vat can dong THEO THOI GIAN, dung chung cho A*, bo toi uu va phep kiem 20 Hz.
     Bo dem tinh moi chu ky ban do (van toc khong doi + phan xa o tuong neu dyn_reflect_), truy van
     chi noi suy. t_abs: thoi gian tuyet doi (ros::Time::toSec). */
  int    dynPredNum() const { return (int)dyn_pred_.size(); }
  bool   dynPredAt(int i, double t_abs, Eigen::Vector3d& c, Eigen::Vector3d& half, int& type) const;
  double dynPredDist(int i, const Eigen::Vector3d& p, double t_abs, Eigen::Vector3d* grad = nullptr) const;
  /* [CD2 25/11 A] cho_toan_cuc = true: lop goi la A* duong toan cuc; neu dyn_ct_global_ = false thi bo cac muc re tiep */
  double dynPredMinDist(const Eigen::Vector3d& p, double t_abs, bool cho_toan_cuc = false) const;
  bool   dynPredUnc(int i, double t_abs, Eigen::Vector3d& u, double& e) const;   // [CD2 13/11 huong 1]
  /* [M7 11/12] (b1) tat tam vung bat dinh cho MOT lan tim duong A* khan (node chay mot luong ros::spin nen bat/tat
     quanh lan goi search la an toan); false = nhu cu */
  void   setDynUncOff(bool b) { dyn_unc_off_ = b; }
  /* [Luan van - M7b] vi tri du doan cua UAV hang xom thu k (thu tu trong sdf_map/neighbors) tai t_abs; false = chua co */
  bool   neighborAt(int k, double t_abs, Eigen::Vector3d& c) const;
  /* [M7 26/12] luc nhan quy dao moi gan nhat cua mot UAV hang xom / luc du doan duoc lam moi gan nhat (dong ho ROS) */
  double nbRxTime() const { return nb_rx_t_; }
  double lastPredTime() const { return last_pred_t_; }
  /* [Luan van - M7b S2] nhu dynPredMinDist nhung BO cac UAV hang xom (chi vat can dong that) */
  double dynPredMinDistObs(const Eigen::Vector3d& p, double t_abs) const;
  /* [M7 24/12] nhu dynPredMinDist nhung KHONG vung bat dinh va bo nhanh "di thang xuyen cot": khoang cach theo duong du
     doan kha di nhat (vat can + re tiep + UAV hang xom), dung de xet cho treo (fsm/hold_on_fail) */
  double dynPredMinDistReal(const Eigen::Vector3d& p, double t_abs);
  /* [CD2 13/11] so vat can dang du doan; ma + van toc (xy) ma ban du doan hien tai dung cho vat can thu i */
  bool dynPredVel(int i, int& id, Eigen::Vector3d& v) const {
    if (i < 0 || i >= (int)dyn_pred_.size()) return false;
    id = dyn_pred_[i].id;
    v  = dyn_pred_[i].v0;
    return true;
  }
  /* [CD2 09/11] Khoang cach tu pos toi MAT GAN NHAT cua o bi chiem THAT (chua phinh) trong ban kinh r_max;
     khong co o nao thi tra r_max. Diem dam may nam trong o nen day la can duoi cua khoang cach toi diem
     that (sai toi da ~1 o, ve phia an toan) - khac ESDF tren ban do phinh, luong tu 0.1*sqrt(n). */
  double rawObstacleDist(const Eigen::Vector3d& pos, double r_max);
  bool dodgePoint(const Eigen::Vector3d& p, const Eigen::Vector3d& goal, double margin,
                  Eigen::Vector3d& q);   // [CD2] diem ne ngang khoi vet quet phia truoc vat can

  inline void boundIndex(Eigen::Vector3i& id);
  inline bool isUnknown(const Eigen::Vector3i& id);
  inline bool isUnknown(const Eigen::Vector3d& pos);
  inline bool isKnownFree(const Eigen::Vector3i& id);
  inline bool isKnownOccupied(const Eigen::Vector3i& id);

  // distance field management
  inline double getDistance(const Eigen::Vector3d& pos);
  inline double getDistance(const Eigen::Vector3i& id);
  inline double getDistWithGradTrilinear(Eigen::Vector3d pos, Eigen::Vector3d& grad);
  void getSurroundPts(const Eigen::Vector3d& pos, Eigen::Vector3d pts[2][2][2], Eigen::Vector3d& diff);
  // /inline void setLocalRange(Eigen::Vector3d min_pos, Eigen::Vector3d
  // max_pos);

  void updateESDF3d();
  void getSliceESDF(const double height, const double res, const Eigen::Vector4d& range,
                    vector<Eigen::Vector3d>& slice, vector<Eigen::Vector3d>& grad,
                    int sign = 1);  // 1 pos, 2 neg, 3 combined
  void initMap(ros::NodeHandle& nh);

  void publishMap();
  void publishMapInflate(bool all_info = false);
  void publishMemory();   // [CD1]
  void publishESDF();
  void publishUpdateRange();

  void publishUnknown();
  void publishDepth();

  void checkDist();
  bool hasDepthObservation();
  bool odomValid();
  void getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size);
  double getResolution();
  Eigen::Vector3d getOrigin();
  int getVoxelNum();

  typedef std::shared_ptr<SDFMap> Ptr;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  MappingParameters mp_;
  MappingData md_;
  bool dyn_unc_off_ = false;   // [M7 11/12] (b1)

  template <typename F_get_val, typename F_set_val>
  void fillESDF(F_get_val f_get_val, F_set_val f_set_val, int start, int end, int dim);

  // get depth image and camera pose
  void depthPoseCallback(const sensor_msgs::ImageConstPtr& img,
                         const geometry_msgs::PoseStampedConstPtr& pose);
  void depthOdomCallback(const sensor_msgs::ImageConstPtr& img, const nav_msgs::OdometryConstPtr& odom);
  void depthCallback(const sensor_msgs::ImageConstPtr& img);
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& img);
  void poseCallback(const geometry_msgs::PoseStampedConstPtr& pose);
  void odomCallback(const nav_msgs::OdometryConstPtr& odom);

  // update occupancy by raycasting, and update ESDF
  void updateOccupancyCallback(const ros::TimerEvent& /*event*/);
  void updateESDFCallback(const ros::TimerEvent& /*event*/);
  void visCallback(const ros::TimerEvent& /*event*/);

  // main update process
  void projectDepthImage();
  void raycastProcess();
  void clearAndInflateLocalMap();
  void applyVirtualBounds();   // [CD2] san ao + tran ao, dung chung hai nhanh
  void dynObjCallback(const visualization_msgs::MarkerConstPtr& msg);  // [CD2] P2
  void markDynSweep();         // [CD2] P2: ghi vet quet vao luoi chiem dung

  inline void inflatePoint(const Eigen::Vector3i& pt, int step, vector<Eigen::Vector3i>& pts);
  int setCacheOccupancy(Eigen::Vector3d pos, int occ);
  Eigen::Vector3d closetPointInMap(const Eigen::Vector3d& pt, const Eigen::Vector3d& camera_pt);

  // typedef message_filters::sync_policies::ExactTime<sensor_msgs::Image,
  // nav_msgs::Odometry> SyncPolicyImageOdom; typedef
  // message_filters::sync_policies::ExactTime<sensor_msgs::Image,
  // geometry_msgs::PoseStamped> SyncPolicyImagePose;
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, nav_msgs::Odometry>
      SyncPolicyImageOdom;
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, geometry_msgs::PoseStamped>
      SyncPolicyImagePose;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyImagePose>> SynchronizerImagePose;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyImageOdom>> SynchronizerImageOdom;

  ros::NodeHandle node_;
  shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> depth_sub_;
  shared_ptr<message_filters::Subscriber<geometry_msgs::PoseStamped>> pose_sub_;
  shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_;
  SynchronizerImagePose sync_image_pose_;
  SynchronizerImageOdom sync_image_odom_;

  ros::Subscriber indep_depth_sub_, indep_odom_sub_, indep_pose_sub_, indep_cloud_sub_;

  // [CD2] P2 — vat can dong doc tu /dynamic/obj
  ros::Subscriber dyn_obj_sub_;
  struct DynObjState {
    Eigen::Vector3d c, scale, v;
    int    type;      // 1 = CUBE, 3 = CYLINDER
    double t;
    bool   has_v;
    double w;        // [CD2 25/11] toc do re uoc luong (rad/s, duong = nguoc chieu kim dong ho)
    double t_jump;   // [CD2 25/11] luc huong doi dot ngot gan nhat (bat lai)
  };
  std::map<int, DynObjState> dyn_objs_;
  struct DynPred {   // [CD2 P3] quy dao du doan cua mot vat can, moi dt giay tu t0
    double t0, dt;
    std::vector<Eigen::Vector3d> c;
    Eigen::Vector3d half;
    int type;
    int id = -1;                                   // [CD2 13/11] ma vat can
    Eigen::Vector3d v0 = Eigen::Vector3d::Zero();  // [CD2 13/11] van toc dung de du doan
    bool xuyen = false;                            // [M7 24/12] nhanh phu di thang XUYEN vat can tinh (dyn_reflect_both)
    bool nb = false;                               // [Luan van - M7a] muc la UAV hang xom: quy dao biet truoc, khong vung bat dinh
  };
  std::vector<DynPred> dyn_pred_;
  int dyn_pred_n_ct_ = 0;   // [CD2 25/11 A] so muc TRUOC cac muc re tiep (muc chinh + nhanh phu)
  void updateDynPred();                                                // [CD2 P3]
  double last_pred_t_ = 0.0;   // [M7b 08/12] lan cuoi updateDynPred chay (giay, dong ho ROS)
  /* [Luan van - M7a] UAV hang xom: quy dao lay mau (nav_msgs/Path, moi pose mang thoi diem tuyet doi), mot topic moi
     hang xom, danh sach lay tu tham so sdf_map/neighbors (rong = he mot UAV). */
  std::vector<ros::Subscriber> nb_subs_;
  std::vector<nav_msgs::PathConstPtr> nb_traj_;
  double nb_rx_t_ = -1.0;   // [M7 26/12]
  void neighborCallback(const nav_msgs::PathConstPtr& msg, int k);
  void addNeighborPred(double tnow);
  /* [M7 24/12] cot luoi (ix, iy) co o tinh nao trong lop iz0..iz1 khong; nho ket qua trong mot lan updateDynPred */
  bool columnHitsStatic(int ix, int iy, int iz0, int iz1);
  struct CotNho { std::vector<unsigned> tem; std::vector<char> val; };
  std::map<std::pair<int, int>, CotNho> cot_nho_;
  unsigned cot_tem_ = 1;
  bool footHitsStatic(const DynObjState& o, const Eigen::Vector3d& c);   // [CD2 25/10] than vat can cham vat can tinh
  ros::Publisher map_pub_, esdf_pub_, map_inf_pub_, update_range_pub_;
  ros::Publisher memory_pub_;   // [CD1] toan bo vat can tinh da nho (/sdf_map/memory)
  ros::Publisher unknown_pub_, depth_pub_;
  ros::Timer occ_timer_, esdf_timer_, vis_timer_;

  //
  uniform_real_distribution<double> rand_noise_;
  normal_distribution<double> rand_noise2_;
  default_random_engine eng_;
};

/* ============================== definition of inline function
 * ============================== */

inline int SDFMap::toAddress(const Eigen::Vector3i& id) {
  return id(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) + id(1) * mp_.map_voxel_num_(2) + id(2);
}

inline int SDFMap::toAddress(int& x, int& y, int& z) {
  return x * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) + y * mp_.map_voxel_num_(2) + z;
}

inline void SDFMap::boundIndex(Eigen::Vector3i& id) {
  Eigen::Vector3i id1;
  id1(0) = max(min(id(0), mp_.map_voxel_num_(0) - 1), 0);
  id1(1) = max(min(id(1), mp_.map_voxel_num_(1) - 1), 0);
  id1(2) = max(min(id(2), mp_.map_voxel_num_(2) - 1), 0);
  id = id1;
}

inline double SDFMap::getDistance(const Eigen::Vector3d& pos) {
  Eigen::Vector3i id;
  posToIndex(pos, id);
  boundIndex(id);

  const double d = md_.distance_buffer_all_[toAddress(id)];
  if (mp_.virtual_floor_id_ < 0) return d;
  return std::min(d, (id(2) - mp_.virtual_floor_id_) * mp_.resolution_);   // [M7 16/12] san ao khap noi
}

inline double SDFMap::getDistance(const Eigen::Vector3i& id) {
  Eigen::Vector3i id1 = id;
  boundIndex(id1);
  const double d = md_.distance_buffer_all_[toAddress(id1)];
  if (mp_.virtual_floor_id_ < 0) return d;
  return std::min(d, (id1(2) - mp_.virtual_floor_id_) * mp_.resolution_);   // [M7 16/12] san ao khap noi
}

inline bool SDFMap::isUnknown(const Eigen::Vector3i& id) {
  Eigen::Vector3i id1 = id;
  boundIndex(id1);
  return md_.occupancy_buffer_[toAddress(id1)] < mp_.clamp_min_log_ - 1e-3;
}

inline bool SDFMap::isUnknown(const Eigen::Vector3d& pos) {
  Eigen::Vector3i idc;
  posToIndex(pos, idc);
  return isUnknown(idc);
}

inline bool SDFMap::isKnownFree(const Eigen::Vector3i& id) {
  Eigen::Vector3i id1 = id;
  boundIndex(id1);
  int adr = toAddress(id1);

  // return md_.occupancy_buffer_[adr] >= mp_.clamp_min_log_ &&
  //     md_.occupancy_buffer_[adr] < mp_.min_occupancy_log_;
  return md_.occupancy_buffer_[adr] >= mp_.clamp_min_log_ && md_.occupancy_buffer_inflate_[adr] == 0;
}

inline bool SDFMap::isKnownOccupied(const Eigen::Vector3i& id) {
  Eigen::Vector3i id1 = id;
  boundIndex(id1);
  int adr = toAddress(id1);

  return md_.occupancy_buffer_inflate_[adr] == 1;
}

inline double SDFMap::getDistWithGradTrilinear(Eigen::Vector3d pos, Eigen::Vector3d& grad) {
  if (!isInMap(pos)) {
    grad.setZero();
    return 0;
  }

  /* use trilinear interpolation */
  Eigen::Vector3d pos_m = pos - 0.5 * mp_.resolution_ * Eigen::Vector3d::Ones();

  Eigen::Vector3i idx;
  posToIndex(pos_m, idx);

  Eigen::Vector3d idx_pos, diff;
  indexToPos(idx, idx_pos);

  diff = (pos - idx_pos) * mp_.resolution_inv_;

  double values[2][2][2];
  for (int x = 0; x < 2; x++) {
    for (int y = 0; y < 2; y++) {
      for (int z = 0; z < 2; z++) {
        Eigen::Vector3i current_idx = idx + Eigen::Vector3i(x, y, z);
        values[x][y][z] = getDistance(current_idx);
      }
    }
  }

  double v00 = (1 - diff[0]) * values[0][0][0] + diff[0] * values[1][0][0];
  double v01 = (1 - diff[0]) * values[0][0][1] + diff[0] * values[1][0][1];
  double v10 = (1 - diff[0]) * values[0][1][0] + diff[0] * values[1][1][0];
  double v11 = (1 - diff[0]) * values[0][1][1] + diff[0] * values[1][1][1];
  double v0 = (1 - diff[1]) * v00 + diff[1] * v10;
  double v1 = (1 - diff[1]) * v01 + diff[1] * v11;
  double dist = (1 - diff[2]) * v0 + diff[2] * v1;

  grad[2] = (v1 - v0) * mp_.resolution_inv_;
  grad[1] = ((1 - diff[2]) * (v10 - v00) + diff[2] * (v11 - v01)) * mp_.resolution_inv_;
  grad[0] = (1 - diff[2]) * (1 - diff[1]) * (values[1][0][0] - values[0][0][0]);
  grad[0] += (1 - diff[2]) * diff[1] * (values[1][1][0] - values[0][1][0]);
  grad[0] += diff[2] * (1 - diff[1]) * (values[1][0][1] - values[0][0][1]);
  grad[0] += diff[2] * diff[1] * (values[1][1][1] - values[0][1][1]);

  grad[0] *= mp_.resolution_inv_;

  return dist;
}

inline void SDFMap::setOccupied(Eigen::Vector3d pos) {
  if (!isInMap(pos)) return;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  md_.occupancy_buffer_inflate_[id(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) +
                                id(1) * mp_.map_voxel_num_(2) + id(2)] = 1;
}

inline void SDFMap::setOccupancy(Eigen::Vector3d pos, double occ) {
  if (occ != 1 && occ != 0) {
    cout << "occ value error!" << endl;
    return;
  }

  if (!isInMap(pos)) return;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  md_.occupancy_buffer_[toAddress(id)] = occ;
}

inline int SDFMap::getOccupancy(Eigen::Vector3d pos) {
  if (!isInMap(pos)) return -1;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  return md_.occupancy_buffer_[toAddress(id)] > mp_.min_occupancy_log_ ? 1 : 0;
}

inline int SDFMap::getDynOnly(const Eigen::Vector3d& pos) {   // [CD2]
  if (!isInMap(pos)) return 0;
  Eigen::Vector3i id;
  posToIndex(pos, id);
  return int(md_.dyn_only_buffer_[toAddress(id)]);
}

inline int SDFMap::getInflateOccupancy(Eigen::Vector3d pos) {
  if (!isInMap(pos)) return -1;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  if (mp_.virtual_floor_id_ >= 0 && id(2) <= mp_.virtual_floor_id_) return 1;   // [M7 16/12] san ao khap noi
  return int(md_.occupancy_buffer_inflate_[toAddress(id)]);
}

inline int SDFMap::getOccupancy(Eigen::Vector3i id) {
  if (id(0) < 0 || id(0) >= mp_.map_voxel_num_(0) || id(1) < 0 || id(1) >= mp_.map_voxel_num_(1) ||
      id(2) < 0 || id(2) >= mp_.map_voxel_num_(2))
    return -1;

  return md_.occupancy_buffer_[toAddress(id)] > mp_.min_occupancy_log_ ? 1 : 0;
}

inline bool SDFMap::isInMap(const Eigen::Vector3d& pos) {
  if (pos(0) < mp_.map_min_boundary_(0) + 1e-4 || pos(1) < mp_.map_min_boundary_(1) + 1e-4 ||
      pos(2) < mp_.map_min_boundary_(2) + 1e-4) {
    // cout << "less than min range!" << endl;
    return false;
  }
  if (pos(0) > mp_.map_max_boundary_(0) - 1e-4 || pos(1) > mp_.map_max_boundary_(1) - 1e-4 ||
      pos(2) > mp_.map_max_boundary_(2) - 1e-4) {
    return false;
  }
  return true;
}

inline bool SDFMap::isInMap(const Eigen::Vector3i& idx) {
  if (idx(0) < 0 || idx(1) < 0 || idx(2) < 0) {
    return false;
  }
  if (idx(0) > mp_.map_voxel_num_(0) - 1 || idx(1) > mp_.map_voxel_num_(1) - 1 ||
      idx(2) > mp_.map_voxel_num_(2) - 1) {
    return false;
  }
  return true;
}

inline void SDFMap::posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id) {
  for (int i = 0; i < 3; ++i) id(i) = floor((pos(i) - mp_.map_origin_(i)) * mp_.resolution_inv_);
}

inline void SDFMap::indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos) {
  for (int i = 0; i < 3; ++i) pos(i) = (id(i) + 0.5) * mp_.resolution_ + mp_.map_origin_(i);
}

inline void SDFMap::inflatePoint(const Eigen::Vector3i& pt, int step, vector<Eigen::Vector3i>& pts) {
  int num = 0;

  /* ---------- + shape inflate ---------- */
  // for (int x = -step; x <= step; ++x)
  // {
  //   if (x == 0)
  //     continue;
  //   pts[num++] = Eigen::Vector3i(pt(0) + x, pt(1), pt(2));
  // }
  // for (int y = -step; y <= step; ++y)
  // {
  //   if (y == 0)
  //     continue;
  //   pts[num++] = Eigen::Vector3i(pt(0), pt(1) + y, pt(2));
  // }
  // for (int z = -1; z <= 1; ++z)
  // {
  //   pts[num++] = Eigen::Vector3i(pt(0), pt(1), pt(2) + z);
  // }

  /* ---------- all inflate ---------- */
  for (int x = -step; x <= step; ++x)
    for (int y = -step; y <= step; ++y)
      for (int z = -step; z <= step; ++z) {
        pts[num++] = Eigen::Vector3i(pt(0) + x, pt(1) + y, pt(2) + z);
      }
}

#endif