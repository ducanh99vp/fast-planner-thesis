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



#include "plan_env/sdf_map.h"
#include <sstream>   // [Luan van - M7a] tach danh sach topic hang xom

// #define current_img_ md_.depth_image_[image_cnt_ & 1]
// #define last_img_ md_.depth_image_[!(image_cnt_ & 1)]

void SDFMap::initMap(ros::NodeHandle& nh) {
  node_ = nh;

  /* get parameter */
  double x_size, y_size, z_size;
  node_.param("sdf_map/resolution", mp_.resolution_, -1.0);
  node_.param("sdf_map/map_size_x", x_size, -1.0);
  node_.param("sdf_map/map_size_y", y_size, -1.0);
  node_.param("sdf_map/map_size_z", z_size, -1.0);
  node_.param("sdf_map/local_update_range_x", mp_.local_update_range_(0), -1.0);
  node_.param("sdf_map/local_update_range_y", mp_.local_update_range_(1), -1.0);
  node_.param("sdf_map/local_update_range_z", mp_.local_update_range_(2), -1.0);
  node_.param("sdf_map/obstacles_inflation", mp_.obstacles_inflation_, -1.0);

  node_.param("sdf_map/fx", mp_.fx_, -1.0);
  node_.param("sdf_map/fy", mp_.fy_, -1.0);
  node_.param("sdf_map/cx", mp_.cx_, -1.0);
  node_.param("sdf_map/cy", mp_.cy_, -1.0);

  node_.param("sdf_map/use_depth_filter", mp_.use_depth_filter_, true);
  node_.param("sdf_map/depth_filter_tolerance", mp_.depth_filter_tolerance_, -1.0);
  node_.param("sdf_map/depth_filter_maxdist", mp_.depth_filter_maxdist_, -1.0);
  node_.param("sdf_map/depth_filter_mindist", mp_.depth_filter_mindist_, -1.0);
  node_.param("sdf_map/depth_filter_margin", mp_.depth_filter_margin_, -1);
  node_.param("sdf_map/k_depth_scaling_factor", mp_.k_depth_scaling_factor_, -1.0);
  node_.param("sdf_map/skip_pixel", mp_.skip_pixel_, -1);

  node_.param("sdf_map/p_hit", mp_.p_hit_, 0.70);
  node_.param("sdf_map/p_miss", mp_.p_miss_, 0.35);
  node_.param("sdf_map/p_min", mp_.p_min_, 0.12);
  node_.param("sdf_map/p_max", mp_.p_max_, 0.97);
  node_.param("sdf_map/p_occ", mp_.p_occ_, 0.80);
  node_.param("sdf_map/min_ray_length", mp_.min_ray_length_, -0.1);
  node_.param("sdf_map/max_ray_length", mp_.max_ray_length_, -0.1);

  node_.param("sdf_map/esdf_slice_height", mp_.esdf_slice_height_, -0.1);
  node_.param("sdf_map/visualization_truncate_height", mp_.visualization_truncate_height_, -0.1);
  node_.param("sdf_map/virtual_ceil_height", mp_.virtual_ceil_height_, -0.1);

  node_.param("sdf_map/show_occ_time", mp_.show_occ_time_, false);
  node_.param("sdf_map/show_esdf_time", mp_.show_esdf_time_, false);
  node_.param("sdf_map/pose_type", mp_.pose_type_, 1);

  node_.param("sdf_map/frame_id", mp_.frame_id_, string("world"));
  node_.param("sdf_map/local_bound_inflate", mp_.local_bound_inflate_, 1.0);
  node_.param("sdf_map/local_map_margin", mp_.local_map_margin_, 1);
  node_.param("sdf_map/ground_height", mp_.ground_height_, 1.0);
  /* [CD2] San ao. Ban do ngoai troi random_forest KHONG co san, nen z = 0 la
     khong gian trong va planner ra lenh bay la la mat dat (do duoc: z trung
     binh 0.07 m tren ca chuyen). Gia tri rat am = tat, giu hanh vi cu. */
  node_.param("sdf_map/virtual_floor_height", mp_.virtual_floor_height_, -1e5);
  node_.param("sdf_map/virtual_floor_global", mp_.virtual_floor_global_, false);   // [M7 16/12] san ao khap ban do
  /* [CD2] P2: vet quet vat can dong. T < 0 = tat, ban do giu nguyen nhu P0.
     inflate < 0 = dung lai obstacles_inflation_ cua vat can tinh. */
  node_.param("sdf_map/dyn_sweep_T", mp_.dyn_sweep_T_, -1.0);
  node_.param("sdf_map/dyn_sweep_inflate", mp_.dyn_sweep_inflate_, -1.0);
  node_.param("sdf_map/dyn_reflect", mp_.dyn_reflect_, false);   // [CD2 25/10] false = thang (nhu P2)
  node_.param("sdf_map/dyn_static_full", mp_.dyn_static_full_, false);   // [M7 24/12] false = nhu cu
  if (mp_.dyn_static_full_) ROS_WARN("[M7 va cot] du doan va vat can tinh: xet ca chieu cao than vat can");
  node_.param("sdf_map/dyn_pred_T", mp_.dyn_pred_T_, -1.0);      // [CD2 P3] <= 0 = tat
  node_.param("sdf_map/empty_cloud_pred", mp_.empty_cloud_pred_, false);   // [M7b 08/12] false = nhu cu
  node_.param("sdf_map/dyn_pred_pair", mp_.dyn_pred_pair_, false);   // [CD2 P3 26/10]
  node_.param("sdf_map/dyn_unc_acc", mp_.dyn_unc_acc_, -1.0);        // [CD2 13/11 huong 1] <= 0 = tat
  node_.param("sdf_map/dyn_unc_max", mp_.dyn_unc_max_, 0.5);         // [CD2 13/11 huong 1]
  node_.param("sdf_map/dyn_unc_iso", mp_.dyn_unc_iso_, false);       // [CD2 17/11 buoc 2]
  node_.param("sdf_map/dyn_on_ground", mp_.dyn_on_ground_, false);   // [M7 15/12] vat can dong dung tren san
  if (mp_.dyn_on_ground_) ROS_WARN("[M7 san] vat can dong day <= 0.1 m coi la dung tren san: khong thoat qua mat day");
  node_.param("sdf_map/dyn_reflect_both", mp_.dyn_reflect_both_, false);   // [CD2 17/11 buoc 2]
  if (mp_.dyn_reflect_both_) ROS_WARN("[CD2 hai nhanh] du doan phan xa o vat can tinh: giu ca nhanh di thang");
  node_.param("sdf_map/dyn_ct", mp_.dyn_ct_, false);                 // [CD2 25/11] nhanh re tiep
  node_.param("sdf_map/dyn_ct_wmin", mp_.dyn_ct_wmin_, 0.2);
  node_.param("sdf_map/dyn_ct_turn", mp_.dyn_ct_turn_, M_PI);
  node_.param("sdf_map/dyn_ct_wjump", mp_.dyn_ct_wjump_, 3.0);
  node_.param("sdf_map/dyn_ct_range", mp_.dyn_ct_range_, -1.0);    // [CD2 25/11 A] <= 0 = moi vat can (nhu ban dau)
  node_.param("sdf_map/dyn_ct_global", mp_.dyn_ct_global_, true);  // [CD2 25/11 A] true = nhu ban dau
  node_.param("sdf_map/nb_radius", mp_.nb_radius_, 0.267);         // [Luan van - M7a] nua be rong mo hinh UAV
  node_.param("sdf_map/nb_half_h", mp_.nb_half_h_, 0.267);         // [Luan van - M7a]
  if (mp_.dyn_ct_)
    ROS_WARN("[CD2 re tiep] them nhanh du doan RE TIEP: vat can re >= %.2f rad/s giu toc do re (tran dyn_unc_acc / toc do), "
             "toi da %.0f do; doi huong > %.1f rad/s = bat lai; chi vat can cach UAV <= %.1f m (<= 0: moi vat can); "
             "duong toan cuc %s nhanh re tiep", mp_.dyn_ct_wmin_, mp_.dyn_ct_turn_ * 180.0 / M_PI, mp_.dyn_ct_wjump_,
             mp_.dyn_ct_range_, mp_.dyn_ct_global_ ? "CO xet" : "BO QUA");
  /* [CD2 23/11] Bien vung vat can (nguoi dung chot 23/11, thay quyet dinh 03/11): bien chi la quy uoc cua kich ban de
     giu vat can trong vung thu, nen bo du doan duoc biet. Gia tri lay tu CUNG tham so dyn_xy_x/dyn_xy_y cap cho
     obj_generator (xem kino_algorithm.xml). */
  bool dyn_bound;
  node_.param("sdf_map/dyn_bound", dyn_bound, false);
  node_.param("sdf_map/dyn_bound_x", mp_.dyn_bound_x_, -1.0);
  node_.param("sdf_map/dyn_bound_y", mp_.dyn_bound_y_, -1.0);
  if (!dyn_bound) mp_.dyn_bound_x_ = mp_.dyn_bound_y_ = -1.0;
  else ROS_WARN("[CD2 bien] du doan biet bien vung vat can: |x| <= %.2f, |y| <= %.2f (tam, tru 0.1)",
                mp_.dyn_bound_x_ - 0.1, mp_.dyn_bound_y_ - 0.1);
  if (mp_.dyn_unc_acc_ > 0.0)
    ROS_WARN("[CD2 bat dinh] vung bat dinh %s: e(tau) = min(0.5 * %.2f * tau^2, %.2f m)",
             mp_.dyn_unc_iso_ ? "HINH TRON (moi huong nam ngang)" : "doc huong chuyen dong", mp_.dyn_unc_acc_, mp_.dyn_unc_max_);
  /* [CD1] Ban do co tri nho. false = ban goc: moi chu ky xoa hop cuc bo roi chi chen diem dang thay. */
  node_.param("sdf_map/keep_memory", mp_.keep_memory_, false);

  mp_.local_bound_inflate_ = max(mp_.resolution_, mp_.local_bound_inflate_);
  mp_.resolution_inv_ = 1 / mp_.resolution_;
  mp_.map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_.ground_height_);
  mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

  mp_.prob_hit_log_ = logit(mp_.p_hit_);
  mp_.prob_miss_log_ = logit(mp_.p_miss_);
  mp_.clamp_min_log_ = logit(mp_.p_min_);
  mp_.clamp_max_log_ = logit(mp_.p_max_);
  mp_.min_occupancy_log_ = logit(mp_.p_occ_);
  mp_.unknown_flag_ = 0.01;

  cout << "hit: " << mp_.prob_hit_log_ << endl;
  cout << "miss: " << mp_.prob_miss_log_ << endl;
  cout << "min log: " << mp_.clamp_min_log_ << endl;
  cout << "max: " << mp_.clamp_max_log_ << endl;
  cout << "thresh log: " << mp_.min_occupancy_log_ << endl;

  for (int i = 0; i < 3; ++i) mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);

  /* [M7 16/12] San ao truoc day chi duoc ve (applyVirtualBounds) va chi vao ESDF ben trong local_bound_ = hop bao cac
     diem cam bien + vi tri UAV. Bai trong (khong cot trong 5 m phia truoc) thi hop dung ngay sau UAV: phia truoc khong
     co san, ESDF giu gia tri khoi tao 10000 -> bo toi uu keo dai da ha xuyen san, phep kiem 20 Hz cung khong thay (CD3
     S0 h9: ke hoach z -0,19, UAV xuong 0,024 m). San ao la mat phang biet truoc nen tinh thang khi doc: o z <= floor_id
     la chiem; khoang cach = (k - floor_id) * res, dung bang gia tri ESDF ra khi san nam trong hop (o 9: 0, o 10: 0,1,
     o 8: -0,1). Viec ve san trong hop (applyVirtualBounds) giu nguyen. */
  if (mp_.virtual_floor_global_ && mp_.virtual_floor_height_ > mp_.map_origin_(2)) {
    mp_.virtual_floor_id_ = floor((mp_.virtual_floor_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_);
    mp_.virtual_floor_id_ = min(max(mp_.virtual_floor_id_, 0), mp_.map_voxel_num_(2) - 1);
    ROS_WARN("[M7 san ao] san ao khap ban do: o z <= %d (z < %.2f m) la chiem khi doc ban do", mp_.virtual_floor_id_,
             mp_.map_origin_(2) + (mp_.virtual_floor_id_ + 1) * mp_.resolution_);
  }

  mp_.map_min_boundary_ = mp_.map_origin_;
  mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;

  mp_.map_min_idx_ = Eigen::Vector3i::Zero();
  mp_.map_max_idx_ = mp_.map_voxel_num_ - Eigen::Vector3i::Ones();

  // initialize data buffers

  int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);

  md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
  md_.occupancy_buffer_neg = vector<char>(buffer_size, 0);
  md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);
  md_.dyn_only_buffer_ = vector<char>(buffer_size, 0);   // [CD2]
  md_.occupancy_buffer_raw_ = vector<char>(buffer_size, 0);   // [CD2 09/11]

  md_.distance_buffer_ = vector<double>(buffer_size, 10000);
  md_.distance_buffer_neg_ = vector<double>(buffer_size, 10000);
  md_.distance_buffer_all_ = vector<double>(buffer_size, 10000);

  md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
  md_.count_hit_ = vector<short>(buffer_size, 0);
  md_.flag_rayend_ = vector<char>(buffer_size, -1);
  md_.flag_traverse_ = vector<char>(buffer_size, -1);

  md_.tmp_buffer1_ = vector<double>(buffer_size, 0);
  md_.tmp_buffer2_ = vector<double>(buffer_size, 0);
  md_.raycast_num_ = 0;

  md_.proj_points_.resize(640 * 480 / mp_.skip_pixel_ / mp_.skip_pixel_);
  md_.proj_points_cnt = 0;

  /* init callback */

  depth_sub_.reset(new message_filters::Subscriber<sensor_msgs::Image>(node_, "/sdf_map/depth", 50));

  if (mp_.pose_type_ == POSE_STAMPED) {
    pose_sub_.reset(
        new message_filters::Subscriber<geometry_msgs::PoseStamped>(node_, "/sdf_map/pose", 25));

    sync_image_pose_.reset(new message_filters::Synchronizer<SyncPolicyImagePose>(
        SyncPolicyImagePose(100), *depth_sub_, *pose_sub_));
    sync_image_pose_->registerCallback(boost::bind(&SDFMap::depthPoseCallback, this, _1, _2));

  } else if (mp_.pose_type_ == ODOMETRY) {
    odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(node_, "/sdf_map/odom", 100));

    sync_image_odom_.reset(new message_filters::Synchronizer<SyncPolicyImageOdom>(
        SyncPolicyImageOdom(100), *depth_sub_, *odom_sub_));
    sync_image_odom_->registerCallback(boost::bind(&SDFMap::depthOdomCallback, this, _1, _2));
  }

  // use odometry and point cloud

  indep_cloud_sub_ =
      node_.subscribe<sensor_msgs::PointCloud2>("/sdf_map/cloud", 10, &SDFMap::cloudCallback, this);
  if (mp_.dyn_sweep_T_ >= 0.0 || mp_.dyn_pred_T_ > 0.0)   // [CD2] P2 / P3
    dyn_obj_sub_ = node_.subscribe("/dynamic/obj", 50, &SDFMap::dynObjCallback, this);
  /* [Luan van - M7a] UAV hang xom. sdf_map/neighbors = cac topic nav_msgs/Path cach nhau boi dau cach
     (vd "/uav1/swarm/traj /uav2/swarm/traj"). Rong (mac dinh) = he mot UAV: khong tao subscriber nao. */
  std::string nb_list;
  node_.param("sdf_map/neighbors", nb_list, std::string(""));
  std::istringstream nb_ss(nb_list);
  for (std::string tp; nb_ss >> tp;) {
    const int k = (int)nb_subs_.size();
    nb_traj_.push_back(nav_msgs::PathConstPtr());
    nb_subs_.push_back(node_.subscribe<nav_msgs::Path>(tp, 5, boost::bind(&SDFMap::neighborCallback, this, _1, k)));
    ROS_WARN("[M7a] UAV hang xom %d: %s (tru r = %.3f m, nua cao %.3f m)", k, tp.c_str(), mp_.nb_radius_, mp_.nb_half_h_);
  }
  indep_odom_sub_ =
      node_.subscribe<nav_msgs::Odometry>("/sdf_map/odom", 10, &SDFMap::odomCallback, this);

  occ_timer_ = node_.createTimer(ros::Duration(0.05), &SDFMap::updateOccupancyCallback, this);
  esdf_timer_ = node_.createTimer(ros::Duration(0.05), &SDFMap::updateESDFCallback, this);
  vis_timer_ = node_.createTimer(ros::Duration(0.05), &SDFMap::visCallback, this);

  map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/occupancy", 10);
  map_inf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/occupancy_inflate", 10);
  memory_pub_  = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/memory", 1);   // [CD1]
  esdf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/esdf", 10);
  update_range_pub_ = node_.advertise<visualization_msgs::Marker>("/sdf_map/update_range", 10);

  unknown_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/unknown", 10);
  depth_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/depth_cloud", 10);

  md_.occ_need_update_ = false;
  md_.local_updated_ = false;
  md_.esdf_need_update_ = false;
  md_.has_first_depth_ = false;
  md_.has_odom_ = false;
  md_.has_cloud_ = false;
  md_.image_cnt_ = 0;

  md_.esdf_time_ = 0.0;
  md_.fuse_time_ = 0.0;
  md_.update_num_ = 0;
  md_.max_esdf_time_ = 0.0;
  md_.max_fuse_time_ = 0.0;

  rand_noise_ = uniform_real_distribution<double>(-0.2, 0.2);
  rand_noise2_ = normal_distribution<double>(0, 0.2);
  random_device rd;
  eng_ = default_random_engine(rd());
}

void SDFMap::resetBuffer() {
  Eigen::Vector3d min_pos = mp_.map_min_boundary_;
  Eigen::Vector3d max_pos = mp_.map_max_boundary_;

  resetBuffer(min_pos, max_pos);

  md_.local_bound_min_ = Eigen::Vector3i::Zero();
  md_.local_bound_max_ = mp_.map_voxel_num_ - Eigen::Vector3i::Ones();
}

void SDFMap::resetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos) {

  Eigen::Vector3i min_id, max_id;
  posToIndex(min_pos, min_id);
  posToIndex(max_pos, max_id);

  boundIndex(min_id);
  boundIndex(max_id);

  /* reset occ and dist buffer */
  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
      for (int z = min_id(2); z <= max_id(2); ++z) {
        md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
        md_.dyn_only_buffer_[toAddress(x, y, z)] = 0;   // [CD2]
        md_.occupancy_buffer_raw_[toAddress(x, y, z)] = 0;   // [CD2 09/11]
        md_.distance_buffer_[toAddress(x, y, z)] = 10000;
      }
}

template <typename F_get_val, typename F_set_val>
void SDFMap::fillESDF(F_get_val f_get_val, F_set_val f_set_val, int start, int end, int dim) {
  int v[mp_.map_voxel_num_(dim)];
  double z[mp_.map_voxel_num_(dim) + 1];

  int k = start;
  v[start] = start;
  z[start] = -std::numeric_limits<double>::max();
  z[start + 1] = std::numeric_limits<double>::max();

  for (int q = start + 1; q <= end; q++) {
    k++;
    double s;

    do {
      k--;
      s = ((f_get_val(q) + q * q) - (f_get_val(v[k]) + v[k] * v[k])) / (2 * q - 2 * v[k]);
    } while (s <= z[k]);

    k++;

    v[k] = q;
    z[k] = s;
    z[k + 1] = std::numeric_limits<double>::max();
  }

  k = start;

  for (int q = start; q <= end; q++) {
    while (z[k + 1] < q) k++;
    double val = (q - v[k]) * (q - v[k]) + f_get_val(v[k]);
    f_set_val(q, val);
  }
}

void SDFMap::updateESDF3d() {
  Eigen::Vector3i min_esdf = md_.local_bound_min_;
  Eigen::Vector3i max_esdf = md_.local_bound_max_;

  /* ========== compute positive DT ========== */

  for (int x = min_esdf[0]; x <= max_esdf[0]; x++) {
    for (int y = min_esdf[1]; y <= max_esdf[1]; y++) {
      fillESDF(
          [&](int z) {
            return md_.occupancy_buffer_inflate_[toAddress(x, y, z)] == 1 ?
                0 :
                std::numeric_limits<double>::max();
          },
          [&](int z, double val) { md_.tmp_buffer1_[toAddress(x, y, z)] = val; }, min_esdf[2],
          max_esdf[2], 2);
    }
  }

  for (int x = min_esdf[0]; x <= max_esdf[0]; x++) {
    for (int z = min_esdf[2]; z <= max_esdf[2]; z++) {
      fillESDF([&](int y) { return md_.tmp_buffer1_[toAddress(x, y, z)]; },
               [&](int y, double val) { md_.tmp_buffer2_[toAddress(x, y, z)] = val; }, min_esdf[1],
               max_esdf[1], 1);
    }
  }

  for (int y = min_esdf[1]; y <= max_esdf[1]; y++) {
    for (int z = min_esdf[2]; z <= max_esdf[2]; z++) {
      fillESDF([&](int x) { return md_.tmp_buffer2_[toAddress(x, y, z)]; },
               [&](int x, double val) {
                 md_.distance_buffer_[toAddress(x, y, z)] = mp_.resolution_ * std::sqrt(val);
                 //  min(mp_.resolution_ * std::sqrt(val),
                 //      md_.distance_buffer_[toAddress(x, y, z)]);
               },
               min_esdf[0], max_esdf[0], 0);
    }
  }

  /* ========== compute negative distance ========== */
  for (int x = min_esdf(0); x <= max_esdf(0); ++x)
    for (int y = min_esdf(1); y <= max_esdf(1); ++y)
      for (int z = min_esdf(2); z <= max_esdf(2); ++z) {

        int idx = toAddress(x, y, z);
        if (md_.occupancy_buffer_inflate_[idx] == 0) {
          md_.occupancy_buffer_neg[idx] = 1;

        } else if (md_.occupancy_buffer_inflate_[idx] == 1) {
          md_.occupancy_buffer_neg[idx] = 0;
        } else {
          ROS_ERROR("what?");
        }
      }

  ros::Time t1, t2;

  for (int x = min_esdf[0]; x <= max_esdf[0]; x++) {
    for (int y = min_esdf[1]; y <= max_esdf[1]; y++) {
      fillESDF(
          [&](int z) {
            return md_.occupancy_buffer_neg[x * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) +
                                            y * mp_.map_voxel_num_(2) + z] == 1 ?
                0 :
                std::numeric_limits<double>::max();
          },
          [&](int z, double val) { md_.tmp_buffer1_[toAddress(x, y, z)] = val; }, min_esdf[2],
          max_esdf[2], 2);
    }
  }

  for (int x = min_esdf[0]; x <= max_esdf[0]; x++) {
    for (int z = min_esdf[2]; z <= max_esdf[2]; z++) {
      fillESDF([&](int y) { return md_.tmp_buffer1_[toAddress(x, y, z)]; },
               [&](int y, double val) { md_.tmp_buffer2_[toAddress(x, y, z)] = val; }, min_esdf[1],
               max_esdf[1], 1);
    }
  }

  for (int y = min_esdf[1]; y <= max_esdf[1]; y++) {
    for (int z = min_esdf[2]; z <= max_esdf[2]; z++) {
      fillESDF([&](int x) { return md_.tmp_buffer2_[toAddress(x, y, z)]; },
               [&](int x, double val) {
                 md_.distance_buffer_neg_[toAddress(x, y, z)] = mp_.resolution_ * std::sqrt(val);
               },
               min_esdf[0], max_esdf[0], 0);
    }
  }

  /* ========== combine pos and neg DT ========== */
  for (int x = min_esdf(0); x <= max_esdf(0); ++x)
    for (int y = min_esdf(1); y <= max_esdf(1); ++y)
      for (int z = min_esdf(2); z <= max_esdf(2); ++z) {

        int idx = toAddress(x, y, z);
        md_.distance_buffer_all_[idx] = md_.distance_buffer_[idx];

        if (md_.distance_buffer_neg_[idx] > 0.0)
          md_.distance_buffer_all_[idx] += (-md_.distance_buffer_neg_[idx] + mp_.resolution_);
      }
}

int SDFMap::setCacheOccupancy(Eigen::Vector3d pos, int occ) {
  if (occ != 1 && occ != 0) return INVALID_IDX;

  Eigen::Vector3i id;
  posToIndex(pos, id);
  int idx_ctns = toAddress(id);

  md_.count_hit_and_miss_[idx_ctns] += 1;

  if (md_.count_hit_and_miss_[idx_ctns] == 1) {
    md_.cache_voxel_.push(id);
  }

  if (occ == 1) md_.count_hit_[idx_ctns] += 1;

  return idx_ctns;
}

void SDFMap::projectDepthImage() {
  // md_.proj_points_.clear();
  md_.proj_points_cnt = 0;

  uint16_t* row_ptr;
  // int cols = current_img_.cols, rows = current_img_.rows;
  int cols = md_.depth_image_.cols;
  int rows = md_.depth_image_.rows;

  double depth;

  Eigen::Matrix3d camera_r = md_.camera_q_.toRotationMatrix();

  // cout << "rotate: " << md_.camera_q_.toRotationMatrix() << endl;
  // std::cout << "pos in proj: " << md_.camera_pos_ << std::endl;

  if (!mp_.use_depth_filter_) {
    for (int v = 0; v < rows; v++) {
      row_ptr = md_.depth_image_.ptr<uint16_t>(v);

      for (int u = 0; u < cols; u++) {

        Eigen::Vector3d proj_pt;
        depth = (*row_ptr++) / mp_.k_depth_scaling_factor_;
        proj_pt(0) = (u - mp_.cx_) * depth / mp_.fx_;
        proj_pt(1) = (v - mp_.cy_) * depth / mp_.fy_;
        proj_pt(2) = depth;

        proj_pt = camera_r * proj_pt + md_.camera_pos_;

        if (u == 320 && v == 240) std::cout << "depth: " << depth << std::endl;
        md_.proj_points_[md_.proj_points_cnt++] = proj_pt;
      }
    }
  }
  /* use depth filter */
  else {

    if (!md_.has_first_depth_)
      md_.has_first_depth_ = true;
    else {
      Eigen::Vector3d pt_cur, pt_world, pt_reproj;

      Eigen::Matrix3d last_camera_r_inv;
      last_camera_r_inv = md_.last_camera_q_.inverse();
      const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

      for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_) {
        row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

        for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_;
             u += mp_.skip_pixel_) {

          depth = (*row_ptr) * inv_factor;
          row_ptr = row_ptr + mp_.skip_pixel_;

          // filter depth
          // depth += rand_noise_(eng_);
          // if (depth > 0.01) depth += rand_noise2_(eng_);

          if (*row_ptr == 0) {
            depth = mp_.max_ray_length_ + 0.1;
          } else if (depth < mp_.depth_filter_mindist_) {
            continue;
          } else if (depth > mp_.depth_filter_maxdist_) {
            depth = mp_.max_ray_length_ + 0.1;
          }

          // project to world frame
          pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
          pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
          pt_cur(2) = depth;

          pt_world = camera_r * pt_cur + md_.camera_pos_;
          // if (!isInMap(pt_world)) {
          //   pt_world = closetPointInMap(pt_world, md_.camera_pos_);
          // }

          md_.proj_points_[md_.proj_points_cnt++] = pt_world;

          // check consistency with last image, disabled...
          if (false) {
            pt_reproj = last_camera_r_inv * (pt_world - md_.last_camera_pos_);
            double uu = pt_reproj.x() * mp_.fx_ / pt_reproj.z() + mp_.cx_;
            double vv = pt_reproj.y() * mp_.fy_ / pt_reproj.z() + mp_.cy_;

            if (uu >= 0 && uu < cols && vv >= 0 && vv < rows) {
              if (fabs(md_.last_depth_image_.at<uint16_t>((int)vv, (int)uu) * inv_factor -
                       pt_reproj.z()) < mp_.depth_filter_tolerance_) {
                md_.proj_points_[md_.proj_points_cnt++] = pt_world;
              }
            } else {
              md_.proj_points_[md_.proj_points_cnt++] = pt_world;
            }
          }
        }
      }
    }
  }

  /* maintain camera pose for consistency check */

  md_.last_camera_pos_ = md_.camera_pos_;
  md_.last_camera_q_ = md_.camera_q_;
  md_.last_depth_image_ = md_.depth_image_;
}

void SDFMap::raycastProcess() {
  // if (md_.proj_points_.size() == 0)
  if (md_.proj_points_cnt == 0) return;

  ros::Time t1, t2;

  md_.raycast_num_ += 1;

  int vox_idx;
  double length;

  // bounding box of updated region
  double min_x = mp_.map_max_boundary_(0);
  double min_y = mp_.map_max_boundary_(1);
  double min_z = mp_.map_max_boundary_(2);

  double max_x = mp_.map_min_boundary_(0);
  double max_y = mp_.map_min_boundary_(1);
  double max_z = mp_.map_min_boundary_(2);

  RayCaster raycaster;
  Eigen::Vector3d half = Eigen::Vector3d(0.5, 0.5, 0.5);
  Eigen::Vector3d ray_pt, pt_w;

  for (int i = 0; i < md_.proj_points_cnt; ++i) {
    pt_w = md_.proj_points_[i];

    // set flag for projected point

    if (!isInMap(pt_w)) {
      pt_w = closetPointInMap(pt_w, md_.camera_pos_);

      length = (pt_w - md_.camera_pos_).norm();
      if (length > mp_.max_ray_length_) {
        pt_w = (pt_w - md_.camera_pos_) / length * mp_.max_ray_length_ + md_.camera_pos_;
      }
      vox_idx = setCacheOccupancy(pt_w, 0);

    } else {
      length = (pt_w - md_.camera_pos_).norm();

      if (length > mp_.max_ray_length_) {
        pt_w = (pt_w - md_.camera_pos_) / length * mp_.max_ray_length_ + md_.camera_pos_;
        vox_idx = setCacheOccupancy(pt_w, 0);
      } else {
        vox_idx = setCacheOccupancy(pt_w, 1);
      }
    }

    max_x = max(max_x, pt_w(0));
    max_y = max(max_y, pt_w(1));
    max_z = max(max_z, pt_w(2));

    min_x = min(min_x, pt_w(0));
    min_y = min(min_y, pt_w(1));
    min_z = min(min_z, pt_w(2));

    // raycasting between camera center and point

    if (vox_idx != INVALID_IDX) {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_) {
        continue;
      } else {
        md_.flag_rayend_[vox_idx] = md_.raycast_num_;
      }
    }

    raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);

    while (raycaster.step(ray_pt)) {
      Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;
      length = (tmp - md_.camera_pos_).norm();

      // if (length < mp_.min_ray_length_) break;

      vox_idx = setCacheOccupancy(tmp, 0);

      if (vox_idx != INVALID_IDX) {
        if (md_.flag_traverse_[vox_idx] == md_.raycast_num_) {
          break;
        } else {
          md_.flag_traverse_[vox_idx] = md_.raycast_num_;
        }
      }
    }
  }

  // determine the local bounding box for updating ESDF
  min_x = min(min_x, md_.camera_pos_(0));
  min_y = min(min_y, md_.camera_pos_(1));
  min_z = min(min_z, md_.camera_pos_(2));

  max_x = max(max_x, md_.camera_pos_(0));
  max_y = max(max_y, md_.camera_pos_(1));
  max_z = max(max_z, md_.camera_pos_(2));
  max_z = max(max_z, mp_.ground_height_);

  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);

  int esdf_inf = ceil(mp_.local_bound_inflate_ / mp_.resolution_);
  md_.local_bound_max_ += esdf_inf * Eigen::Vector3i(1, 1, 0);
  md_.local_bound_min_ -= esdf_inf * Eigen::Vector3i(1, 1, 0);
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);

  md_.local_updated_ = true;

  // update occupancy cached in queue
  Eigen::Vector3d local_range_min = md_.camera_pos_ - mp_.local_update_range_;
  Eigen::Vector3d local_range_max = md_.camera_pos_ + mp_.local_update_range_;

  Eigen::Vector3i min_id, max_id;
  posToIndex(local_range_min, min_id);
  posToIndex(local_range_max, max_id);
  boundIndex(min_id);
  boundIndex(max_id);

  // std::cout << "cache all: " << md_.cache_voxel_.size() << std::endl;

  while (!md_.cache_voxel_.empty()) {

    Eigen::Vector3i idx = md_.cache_voxel_.front();
    int idx_ctns = toAddress(idx);
    md_.cache_voxel_.pop();

    double log_odds_update =
        md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns] ?
        mp_.prob_hit_log_ :
        mp_.prob_miss_log_;

    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

    if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_) {
      continue;
    } else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_) {
      md_.occupancy_buffer_[idx_ctns] = mp_.clamp_min_log_;
      continue;
    }

    bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) && idx(1) >= min_id(1) &&
        idx(1) <= max_id(1) && idx(2) >= min_id(2) && idx(2) <= max_id(2);
    if (!in_local) {
      md_.occupancy_buffer_[idx_ctns] = mp_.clamp_min_log_;
    }

    md_.occupancy_buffer_[idx_ctns] =
        std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
  }
}

Eigen::Vector3d SDFMap::closetPointInMap(const Eigen::Vector3d& pt, const Eigen::Vector3d& camera_pt) {
  Eigen::Vector3d diff = pt - camera_pt;
  Eigen::Vector3d max_tc = mp_.map_max_boundary_ - camera_pt;
  Eigen::Vector3d min_tc = mp_.map_min_boundary_ - camera_pt;

  double min_t = 1000000;

  for (int i = 0; i < 3; ++i) {
    if (fabs(diff[i]) > 0) {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t) min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t) min_t = t2;
    }
  }

  return camera_pt + (min_t - 1e-3) * diff;
}

void SDFMap::clearAndInflateLocalMap() {
  /*clear outside local*/
  const int vec_margin = 5;
  // Eigen::Vector3i min_vec_margin = min_vec - Eigen::Vector3i(vec_margin,
  // vec_margin, vec_margin); Eigen::Vector3i max_vec_margin = max_vec +
  // Eigen::Vector3i(vec_margin, vec_margin, vec_margin);

  Eigen::Vector3i min_cut = md_.local_bound_min_ -
      Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  Eigen::Vector3i max_cut = md_.local_bound_max_ +
      Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  boundIndex(min_cut);
  boundIndex(max_cut);

  Eigen::Vector3i min_cut_m = min_cut - Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
  Eigen::Vector3i max_cut_m = max_cut + Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
  boundIndex(min_cut_m);
  boundIndex(max_cut_m);

  // clear data outside the local range

  for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
    for (int y = min_cut_m(1); y <= max_cut_m(1); ++y) {

      for (int z = min_cut_m(2); z < min_cut(2); ++z) {
        int idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
        md_.distance_buffer_all_[idx] = 10000;
      }

      for (int z = max_cut(2) + 1; z <= max_cut_m(2); ++z) {
        int idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
        md_.distance_buffer_all_[idx] = 10000;
      }
    }

  for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
    for (int x = min_cut_m(0); x <= max_cut_m(0); ++x) {

      for (int y = min_cut_m(1); y < min_cut(1); ++y) {
        int idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
        md_.distance_buffer_all_[idx] = 10000;
      }

      for (int y = max_cut(1) + 1; y <= max_cut_m(1); ++y) {
        int idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
        md_.distance_buffer_all_[idx] = 10000;
      }
    }

  for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
    for (int z = min_cut_m(2); z <= max_cut_m(2); ++z) {

      for (int x = min_cut_m(0); x < min_cut(0); ++x) {
        int idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
        md_.distance_buffer_all_[idx] = 10000;
      }

      for (int x = max_cut(0) + 1; x <= max_cut_m(0); ++x) {
        int idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
        md_.distance_buffer_all_[idx] = 10000;
      }
    }

  // inflate occupied voxels to compensate robot size

  int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
  // int inf_step_z = 1;
  vector<Eigen::Vector3i> inf_pts(pow(2 * inf_step + 1, 3));
  // inf_pts.resize(4 * inf_step + 3);
  Eigen::Vector3i inf_pt;

  // clear outdated data
  for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
    for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z) {
        md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
      }

  // inflate obstacles
  for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
    for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z) {

        if (md_.occupancy_buffer_[toAddress(x, y, z)] > mp_.min_occupancy_log_) {
          inflatePoint(Eigen::Vector3i(x, y, z), inf_step, inf_pts);

          for (int k = 0; k < (int)inf_pts.size(); ++k) {
            inf_pt = inf_pts[k];
            int idx_inf = toAddress(inf_pt);
            if (idx_inf < 0 ||
                idx_inf >= mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2)) {
              continue;
            }
            md_.occupancy_buffer_inflate_[idx_inf] = 1;
          }
        }
      }

  applyVirtualBounds();   // [CD2]
}

/* [CD2] P2 ---------------------------------------------------------------
 * Moi message /dynamic/obj la MOT vat can. Luu tam, kich thuoc, loai, va uoc
 * luong van toc bang sai phan giua hai tin (lam tron nhe). Day la thong tin
 * "vi tri + van toc" — chua phai bo du doan gi phuc tap.
 * [CD2 03/11] Moc thoi gian = GIO GUI (header.stamp), khong phai gio nhan. Planner chay 1 luong: khi dang
 * lap ke hoach, tin don lai roi duoc doc lien mot luot -> hai tin cung vat can gui cach 33 ms nhung doc cach
 * ~0.3 ms -> van toc vot 60-260 m/s (do 03/11: 24 vat can ~200 lan/luot; 8 vat can 0 lan vi loc dt > 1e-4
 * che duoc). Tin khong co stamp thi dung gio nhan nhu cu. */
void SDFMap::dynObjCallback(const visualization_msgs::MarkerConstPtr& msg) {
  const double t = msg->header.stamp.isZero() ? ros::Time::now().toSec() : msg->header.stamp.toSec();
  const Eigen::Vector3d c(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
  const Eigen::Vector3d sc(msg->scale.x, msg->scale.y, msg->scale.z);
  auto it = dyn_objs_.find(msg->id);
  if (it == dyn_objs_.end()) {
    dyn_objs_[msg->id] = DynObjState{c, sc, Eigen::Vector3d::Zero(), msg->type, t, false, 0.0, -1e9};
    return;
  }
  DynObjState& o = it->second;
  const double dt = t - o.t;
  if (dt < 0.0) return;   // [CD2 03/11] tin cu hon tin da doc: bo
  if (dt > 1e-4) {
    const Eigen::Vector3d v = (c - o.c) / dt;
    const Eigen::Vector3d v_cu = o.v;
    o.v = o.has_v ? Eigen::Vector3d(0.6 * o.v + 0.4 * v) : v;
    /* [CD2 25/11] Toc do re = goc giua hai van toc (da lam muot) lien tiep / dt. Goc doi qua nhanh (> dyn_ct_wjump_)
       la bat lai (cham cot, vat can khac, bien): dat w = 0 va bo qua 0,3 s sau do, vi van toc lam muot con dang
       chuyen tu huong cu sang huong moi (neu khong se doc thanh mot cu re gia). */
    if (o.has_v) {
      const double s0 = v_cu.head<2>().norm(), s1 = o.v.head<2>().norm();
      if (s0 > 0.1 && s1 > 0.1) {
        const double wi = std::atan2(v_cu(0) * o.v(1) - v_cu(1) * o.v(0), v_cu(0) * o.v(0) + v_cu(1) * o.v(1)) / dt;
        if (std::abs(wi) > mp_.dyn_ct_wjump_) { o.w = 0.0; o.t_jump = t; }
        else if (t - o.t_jump > 0.3) o.w = 0.7 * o.w + 0.3 * wi;
      } else {
        o.w = 0.0;
      }
    }
    o.has_v = true;
  }
  o.c = c; o.scale = sc; o.type = msg->type; o.t = t;
}

/* [CD2] P2: VET QUET.
 * Moi vat can duoc ghi vao luoi chiem dung KHONG chi o vi tri hien tai, ma ca
 * vung no se quet qua trong dyn_sweep_T_ giay toi: hinh chieu cua no keo dai
 * theo huong van toc mot doan v*T. A* va bo toi uu se ne vung do nhu ne vat can
 * tinh — rang buoc CUNG.
 *
 * Ve bang cach lay mau doc doan v*T (buoc <= do phan giai), danh dau hinh chieu
 * xy (hop: chu nhat; tru: hinh tron) roi lap day theo z trong chieu cao vat can.
 *
 * CHI ve trong hop ±local_update_range_ quanh UAV: do la vung ma resetBuffer()
 * xoa moi khung hinh. Ve ra ngoai thi khong bao gio duoc xoa -> vet ma. Sau do
 * noi rong local_bound_ de ESDF duoc tinh lai ca o vung vua ve. */
/* [CD2] Co o nao bi chiem boi vat can THAT (khong phai chi do vet quet) trong
 * hinh lap phuong canh 2r quanh pos khong. Dung cho phep kiem quy dao 20 Hz. */
bool SDFMap::nearRealOccupied(const Eigen::Vector3d& pos, double r) {
  Eigen::Vector3i lo, hi;
  posToIndex(pos - Eigen::Vector3d(r, r, r), lo);
  posToIndex(pos + Eigen::Vector3d(r, r, r), hi);
  boundIndex(lo);
  boundIndex(hi);
  if (mp_.virtual_floor_id_ >= 0 && lo(2) <= mp_.virtual_floor_id_) return true;   // [M7 16/12] san ao khap noi
  for (int x = lo(0); x <= hi(0); ++x)
    for (int y = lo(1); y <= hi(1); ++y)
      for (int z = lo(2); z <= hi(2); ++z) {
        const int a = toAddress(x, y, z);
        if (md_.occupancy_buffer_inflate_[a] == 1 && md_.dyn_only_buffer_[a] == 0) return true;
      }
  return false;
}

/* [CD2] NE NGANG. Vet quet ghi vao luoi chiem dung mat thong tin vat can di huong nao: khi
 * UAV da lot vao phan PHIA TRUOC cua vet quet, ESDF day UAV ra mep gan nhat — thuong la mep
 * truoc, tuc chay truoc mui vat can (do 16/10: I1 hat 5 phanh/lui ngay tren lan vat can, I3
 * hat 1 bo chay dong chieu roi bi duoi kip). Ham nay tra ve diem ne q: dich VUONG GOC voi
 * huong di cua vat can, ra ngoai vet quet them margin. Chon phia UAV dang lech sang (giua
 * lan thi phia dich); phia do vuong tuong / vet quet khac thi thu phia kia.
 * Chi xet vat can dang LAO TOI p trong dyn_sweep_T_ giay (p o phia truoc, trong be ngang). */
bool SDFMap::dodgePoint(const Eigen::Vector3d& p, const Eigen::Vector3d& goal, double margin,
                        Eigen::Vector3d& q) {
  if (mp_.dyn_sweep_T_ < 0.0 || dyn_objs_.empty()) return false;
  const double tnow = ros::Time::now().toSec();
  const double infl = (mp_.dyn_sweep_inflate_ >= 0.0) ? mp_.dyn_sweep_inflate_
                                                      : mp_.obstacles_inflation_;
  double best_tc = 1e9;
  bool   found   = false;
  for (const auto& kv : dyn_objs_) {
    const DynObjState& o = kv.second;
    if (tnow - o.t > 0.5 || !o.has_v) continue;
    const Eigen::Vector2d v  = o.v.head<2>();
    const double          sp = v.norm();
    if (sp < 0.1) continue;
    const Eigen::Vector2d u = v / sp, n(-u(1), u(0));
    const Eigen::Vector2d r = p.head<2>() - o.c.head<2>();
    const double w = 0.5 * std::max(o.scale(0), o.scale(1)) + infl;   // nua be ngang vet quet
    const double a = r.dot(u), s = r.dot(n);
    if (a < 0.0 || a > sp * mp_.dyn_sweep_T_ + w || std::abs(s) > w) continue;
    if (p(2) < o.c(2) - 0.5 * o.scale(2) - infl || p(2) > o.c(2) + 0.5 * o.scale(2) + infl) continue;
    const double tc = a / sp;   // vat can toi sau bao lau
    if (tc >= best_tc) continue;
    double sg = std::abs(s) > 0.05 ? (s > 0.0 ? 1.0 : -1.0)
                                   : ((goal.head<2>() - p.head<2>()).dot(n) >= 0.0 ? 1.0 : -1.0);
    for (int k = 0; k < 2; ++k, sg = -sg) {
      Eigen::Vector3d c = p;
      c.head<2>() += (sg * (w + margin) - s) * n;
      if (!isInMap(c) || getInflateOccupancy(c) == 1 || nearRealOccupied(c, 0.15)) continue;
      bool ok = true;   // doan p -> c khong cat vat can that
      for (double f = 0.1; f < 1.0 + 1e-6 && ok; f += 0.1)
        if (nearRealOccupied(p + f * (c - p), 0.1)) ok = false;
      if (!ok) continue;
      q = c; best_tc = tc; found = true;
      break;
    }
  }
  return found;
}

bool SDFMap::columnHitsStatic(int ix, int iy, int iz0, int iz1) {   // [M7 24/12]
  if (ix < 0 || iy < 0 || ix >= mp_.map_voxel_num_(0) || iy >= mp_.map_voxel_num_(1)) return false;
  CotNho& n = cot_nho_[std::make_pair(iz0, iz1)];
  const size_t N = (size_t)mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1);
  if (n.tem.size() != N) { n.tem.assign(N, 0); n.val.assign(N, 0); }
  const size_t a = (size_t)ix * mp_.map_voxel_num_(1) + iy;
  if (n.tem[a] == cot_tem_) return n.val[a];
  bool hit = false;
  for (int iz = iz0; iz <= iz1 && !hit; ++iz) {
    Eigen::Vector3d q;
    indexToPos(Eigen::Vector3i(ix, iy, iz), q);
    hit = getInflateOccupancy(q) == 1 && getDynOnly(q) == 0;
  }
  n.tem[a] = cot_tem_;
  n.val[a] = hit;
  return hit;
}

bool SDFMap::footHitsStatic(const DynObjState& o, const Eigen::Vector3d& c) {
  const double inf = mp_.obstacles_inflation_;
  /* [M7 24/12] ca chieu cao: tu day den dinh than, bot moi dau mot o vi luoi da phinh mot o theo z; khong xuong toi san ao */
  int iz0 = 0, iz1 = -1;
  if (mp_.dyn_static_full_) {
    Eigen::Vector3i lo, hi;
    posToIndex(Eigen::Vector3d(c(0), c(1), c(2) - 0.5 * o.scale(2) + 1.5 * mp_.resolution_), lo);
    posToIndex(Eigen::Vector3d(c(0), c(1), c(2) + 0.5 * o.scale(2) - 1.5 * mp_.resolution_), hi);
    iz0 = std::max(std::max(lo(2), 0), mp_.virtual_floor_id_ + 2);
    iz1 = std::min(hi(2), mp_.map_voxel_num_(2) - 1);
  }
  const double ox = std::max(0.05, 0.5 * o.scale(0) - inf), oy = std::max(0.05, 0.5 * o.scale(1) - inf);
  const double orr = std::max(0.05, 0.5 * o.scale(0) - inf);
  for (double x = c(0) - ox; x <= c(0) + ox + 1e-9; x += 0.5 * mp_.resolution_)
    for (double y = c(1) - oy; y <= c(1) + oy + 1e-9; y += 0.5 * mp_.resolution_) {
      /* [M7 29/12] + 1e-9: tru d 0,5 phinh 0,2 -> orr = 0,05 = dung buoc quet, 4 diem ria nam DUNG tren bien; lam tron loai mat
         diem -> khong thay mep cot -> sot cu quay dau (h5cv5s0 h14; 160 luot: sot 90/4515 -> 2) */
      if (o.type == 3 && (x - c(0)) * (x - c(0)) + (y - c(1)) * (y - c(1)) > orr * orr + 1e-9) continue;
      const Eigen::Vector3d q(x, y, c(2));
      if (mp_.dyn_static_full_) {   // [M7 24/12]
        Eigen::Vector3i id;
        posToIndex(q, id);
        if (columnHitsStatic(id(0), id(1), iz0, iz1)) return true;
        continue;
      }
      if (getInflateOccupancy(q) == 1 && getDynOnly(q) == 0) return true;
    }
  return false;
}

/* [CD2 P3] Bo dem du doan theo thoi gian. Moi vat can: vi tri moi 0.05 s tu luc quan sat cuoi
   toi (bay gio + dyn_pred_T_), van toc ngang khong doi, phan xa khi than cham vat can tinh
   (cung quy tac voi vet quet, footHitsStatic), toi da 2 lan; ket hai phia thi dung yen.
   [CD2 P3 26/10] dyn_pred_pair_: hai vat can dong DUNG NHAU (hop bao chong len, nhu
   LinearObjModel::collide cua obj_generator) thi ca hai dao chieu tren truc lun it nhat, chi khi
   chung dang lai gan nhau (khong dao di dao lai khi con chong), toi da 2 lan moi vat can.
   I3T2B hat 2: hop lan giua dung tru di nguoc chieu, bat nguoc vao UAV dang bam sau lung no.
   De so cap duoc, moi vat can dung chung moc t0 = luc quan sat cu nhat (lech nhau vai ms).
   [CD2 17/11 buoc 2] dyn_reflect_both_: phan xa o vat can tinh chi chac khi vat can di THANG. Vat can dang re co
   the truot qua canh cot ma khong cham (g2 OUT 28: du doan "se bat lai" 2 lan, that te di tiep vao UAV, planner
   khong canh bao toi 0,56 s truoc). Vi vay o lan phan xa DAU TIEN cua moi vat can, them mot NHANH PHU di thang
   tiep (khong phan xa, khong xet dung nhau), la mot muc rieng trong dyn_pred_ dat SAU cac muc chinh: moi noi dung
   deu lay min tren tat ca cac muc nen ca hai nhanh deu la vat can. Truoc diem tach hai nhanh trung nhau. */
void SDFMap::updateDynPred() {
  last_pred_t_ = ros::Time::now().toSec();   // [M7b 08/12]
  ++cot_tem_;   // [M7 24/12] ban do co the da doi: bo ket qua nho cua chu ky truoc
  dyn_pred_.clear();
  dyn_pred_n_ct_ = 0;   // [CD2 25/11 A]
  if (mp_.dyn_pred_T_ <= 0.0) return;
  if (dyn_objs_.empty()) { addNeighborPred(ros::Time::now().toSec()); return; }   // [Luan van - M7a] khong co hang xom = nhu cu
  const double tnow = ros::Time::now().toSec(), dt = 0.05;
  struct St {
    const DynObjState* o;
    int id, n_px, n_pair;
    Eigen::Vector3d c, v;
    double w, quay;   // [CD2 25/11] the gioi re tiep: toc do re (rad/s) va goc da re; the gioi chinh: 0
  };
  std::vector<St> st;
  double t0 = tnow;
  for (const auto& kv : dyn_objs_)
    if (tnow - kv.second.t <= 0.5) t0 = std::min(t0, kv.second.t);
  for (const auto& kv : dyn_objs_) {
    const DynObjState& o = kv.second;
    if (tnow - o.t > 0.5) continue;
    const Eigen::Vector3d v = o.has_v ? Eigen::Vector3d(o.v(0), o.v(1), 0.0) : Eigen::Vector3d::Zero();
    st.push_back(St{&o, kv.first, 0, 0, o.c + v * (t0 - o.t), v, 0.0, 0.0});
    DynPred p;
    p.t0 = t0; p.dt = dt; p.type = o.type; p.half = 0.5 * o.scale;
    p.id = kv.first; p.v0 = v;   // [CD2 13/11]
    p.c.push_back(st.back().c);
    dyn_pred_.push_back(p);
  }
  const std::vector<St> st0 = st;   // [CD2 25/11] trang thai dau, cho the gioi re tiep
  const int n = (int)std::ceil(((tnow - t0) + mp_.dyn_pred_T_) / dt);
  struct Nhanh { size_t src; int k0; Eigen::Vector3d c, v; std::vector<Eigen::Vector3d> path; };   // [CD2 17/11]
  std::vector<Nhanh> nhanh;
  /* [CD2 23/11] Bien vung vat can, dung luat LinearObjModel::update cua obj_generator: tam vuot +-(B - 0.1) thi dat
     lai bang +-(B - 0.1) va dao dau thanh phan van toc theo truc do. Chi dao khi van toc dang huong RA ngoai (vi tri
     ngoai bien do ngoai suy lui t0 < o.t ngay sau mot lan bat that thi van toc da huong vao, khong dao lai). Khong
     gioi han so lan (3 s khong du di het vung). Khong tach nhanh di thang nhu dyn_reflect_both: vat can KHONG the
     vuot bien, nen nhanh di thang qua bien la vo ly; kha nang vat can re di truoc khi toi bien da nam trong vung
     bat dinh. Ap cho ca nhanh phu. */
  auto bienVung = [&](Eigen::Vector3d& c, Eigen::Vector3d& v) -> bool {
    bool dao = false;
    const double B[2] = { mp_.dyn_bound_x_, mp_.dyn_bound_y_ };
    for (int a = 0; a < 2; ++a) {
      if (B[a] <= 0.0) continue;
      const double lim = B[a] - 0.1;
      if (c(a) > lim && v(a) > 0.0) { c(a) = lim;  v(a) = -v(a); dao = true; }
      if (c(a) < -lim && v(a) < 0.0) { c(a) = -lim; v(a) = -v(a); dao = true; }
    }
    return dao;
  };
  /* [CD2 25/11] Vong buoc thoi gian tach thanh ham de chay hai THE GIOI: the gioi chinh (ct = false, van toc khong doi,
     y het truoc 25/11, ghi vao dyn_pred_[i].c va tao nhanh phu dyn_reflect_both) va the gioi RE TIEP (ct = true, xem
     chu thich cuoi ham; khong ghi log, khong tao nhanh phu). */
  auto chay = [&](std::vector<St>& st, bool ct, std::vector<std::vector<Eigen::Vector3d>>& path, std::vector<Nhanh>* nh) {
    std::vector<Eigen::Vector3d> prev(st.size());
    for (int k = 1; k <= n; ++k) {
      for (size_t i = 0; i < st.size(); ++i) {
        St& s = st[i];
        prev[i] = s.c;
        if (ct && s.w != 0.0) {   // [CD2 25/11] quay van toc ngang mot goc w dt (giu toc do)
          const double a = s.w * dt, ca = std::cos(a), sa = std::sin(a);
          s.v = Eigen::Vector3d(ca * s.v(0) - sa * s.v(1), sa * s.v(0) + ca * s.v(1), s.v(2));
          s.quay += std::abs(a);
          if (s.quay >= mp_.dyn_ct_turn_) s.w = 0.0;
        }
        Eigen::Vector3d nx = s.c + s.v * dt;
        if (mp_.dyn_reflect_ && s.v.norm() > 1e-3 && footHitsStatic(*s.o, nx)) {
          if (s.n_px < 2) {
            if (!ct)
              ROS_INFO_THROTTLE(0.5, "[CD2 P3] du doan theo thoi gian: vat can %d cham vat can tinh tai (%.2f, %.2f) sau %.2f s -> phan xa",
                                s.id, nx(0), nx(1), k * dt - (tnow - t0));
            if (nh && mp_.dyn_reflect_both_ && s.n_px == 0) nh->push_back(Nhanh{i, k, nx, s.v, {}});   // nhanh di thang, tu buoc k
            ++s.n_px; s.v = -s.v; s.w = 0.0; nx = s.c + s.v * dt;
            if (footHitsStatic(*s.o, nx)) nx = s.c;
          } else {
            nx = s.c;
          }
        }
        if (bienVung(nx, s.v)) {   // [CD2 23/11]
          s.w = 0.0;
          if (!ct)
            ROS_INFO_THROTTLE(0.5, "[CD2 bien] du doan theo thoi gian: vat can %d cham bien vung tai (%.2f, %.2f) sau %.2f s -> phan xa",
                              s.id, nx(0), nx(1), k * dt - (tnow - t0));
        }
        s.c = nx;
      }
      if (mp_.dyn_pred_pair_)
        for (size_t i = 0; i < st.size(); ++i)
          for (size_t j = i + 1; j < st.size(); ++j) {
            St &a = st[i], &b = st[j];
            const Eigen::Vector3d d = b.c - a.c;
            const Eigen::Vector3d tol = 0.5 * (a.o->scale + b.o->scale) - d.cwiseAbs();
            if (tol.minCoeff() <= 0.0) continue;
            int m;
            tol.minCoeff(&m);
            if (d(m) * (b.v(m) - a.v(m)) >= 0.0) continue;   // dang ra xa nhau: da dao roi
            if (a.n_pair >= 2 || b.n_pair >= 2) continue;
            if (!ct)
              ROS_INFO_THROTTLE(0.5, "[CD2 P3] du doan theo thoi gian: vat can %d va %d dung nhau tai (%.2f, %.2f) sau %.2f s -> ca hai dao chieu",
                                a.id, b.id, 0.5 * (a.c(0) + b.c(0)), 0.5 * (a.c(1) + b.c(1)), k * dt - (tnow - t0));
            a.v(m) = -a.v(m); b.v(m) = -b.v(m);
            a.w = 0.0; b.w = 0.0;
            a.c = prev[i]; b.c = prev[j];
            ++a.n_pair; ++b.n_pair;
          }
      for (size_t i = 0; i < st.size(); ++i) path[i].push_back(st[i].c);
      if (nh)
        for (auto& b : *nh) {
          if (b.k0 < k) { b.c += b.v * dt; bienVung(b.c, b.v); }   // [CD2 23/11] nhanh phu cung bat o bien vung
          b.path.push_back(b.c);
        }
    }
  };
  {
    std::vector<std::vector<Eigen::Vector3d>> path(st.size());
    for (size_t i = 0; i < st.size(); ++i) path[i].swap(dyn_pred_[i].c);
    chay(st, false, path, &nhanh);
    for (size_t i = 0; i < st.size(); ++i) dyn_pred_[i].c.swap(path[i]);
  }
  const size_t n_chinh = st.size();
  for (const auto& b : nhanh) {
    DynPred p = dyn_pred_[b.src];
    p.xuyen = true;   // [M7 24/12]
    p.c.resize(b.k0);                                   // c[0 .. k0-1]: chung voi nhanh chinh
    p.c.insert(p.c.end(), b.path.begin(), b.path.end());   // c[k0 .. n]: di thang
    dyn_pred_.push_back(p);
  }
  dyn_pred_n_ct_ = (int)dyn_pred_.size();   // [CD2 25/11 A] cac muc sau day la re tiep
  /* [CD2 25/11] NHANH RE TIEP. Vat can dang re (toc do re uoc luong tu cac lan quan sat, xem dynObjCallback) thi
     du doan thang lech dan (g5a3 h37: hop 4 re deu 72 do/s suot 1,2 s roi dung tru 15 bat ve phia UAV; du doan thang
     chi thay luc t*-0,79 s, offline du doan re tiep thay tu t*-1,6 s). The gioi thu hai: MOI vat can xuat phat nhu
     the gioi chinh, vat can dang re (|w| >= dyn_ct_wmin_) giu toc do re (tran dyn_unc_acc_ / toc do = gia toc ngang
     toi da da gia dinh cho vung bat dinh), re toi da dyn_ct_turn_; cham cot / vat can khac / bien thi phan xa nhu
     the gioi chinh roi di thang (w = 0). Vat can khong re di thang nhung van co the bi vat can dang re dung phai.
     Muc nao lech duong chinh > 5 cm thi them vao dyn_pred_ (sau muc chinh va nhanh phu): moi noi dung lay min tren
     tat ca muc nen ca duong thang lan duong re deu la vat can (re tiep sai khi vat can het re -> chi la nhanh THEM).
     Gia dinh: vat can dang re thi re tiep voi toc do do (mo hinh CT trong bam muc tieu co dong); khop luat re deu
     cua obj_generator (dyn_var_dir) - phai bao cao la gia dinh. */
  if (mp_.dyn_ct_) {
    std::vector<St> sc = st0;
    int n_re = 0;
    /* [CD2 25/11 A] Moi muc re tiep lam MOI phep truy van du doan cham them (A*, toi uu, kiem 20 Hz): g5 KUTNWBR 10-20/24
       vat can dang re cung luc, phan lon o xa -> lap ke hoach > 0,25 s -> traj_server het quy dao cu -> lenh v = 0 -> nghieng
       toi 68 do (27/33 dinh). dyn_ct_range_ > 0: chi vat can cach UAV (ngang) trong ban kinh do moi re tiep (7 m ~ 3 s x
       (1,5 + 0,8) m/s: xa hon thi trong chan troi du doan khong toi duoc UAV); vat can khac di thang nhu the gioi chinh. */
    for (auto& s : sc) {
      const double sp = s.v.head<2>().norm();
      double w = s.o->w;
      if (mp_.dyn_ct_range_ > 0.0 && (s.c - md_.camera_pos_).head<2>().norm() > mp_.dyn_ct_range_) w = 0.0;
      if (mp_.dyn_unc_acc_ > 0.0) {
        const double wcap = mp_.dyn_unc_acc_ / std::max(sp, 0.1);
        w = std::max(-wcap, std::min(wcap, w));
      }
      s.w = (sp > 0.1 && std::abs(w) >= mp_.dyn_ct_wmin_) ? w : 0.0;
      if (s.w != 0.0) ++n_re;
    }
    if (n_re > 0) {
      std::vector<std::vector<Eigen::Vector3d>> path(sc.size());
      for (size_t i = 0; i < sc.size(); ++i) path[i].push_back(sc[i].c);
      chay(sc, true, path, nullptr);
      int n_them = 0;
      for (size_t i = 0; i < n_chinh; ++i) {
        const auto& cc = dyn_pred_[i].c;
        double lech = 0.0;
        for (size_t k = 0; k < cc.size() && k < path[i].size(); ++k) lech = std::max(lech, (cc[k] - path[i][k]).norm());
        if (lech <= 0.05) continue;
        DynPred p = dyn_pred_[i];
        p.c.swap(path[i]);
        dyn_pred_.push_back(p);
        ++n_them;
        ROS_INFO_THROTTLE(0.5, "[CD2 re tiep] vat can %d re %.0f do/s -> them nhanh re tiep (lech duong thang toi %.2f m); %d vat can dang re, %d nhanh",
                          st0[i].id, st0[i].o->w * 180.0 / M_PI, lech, n_re, n_them);
      }
      ROS_INFO_THROTTLE(0.5, "[CD2 re tiep] chu ky: %d vat can dang re trong pham vi -> them %d muc; tong %d muc du doan (%d truoc re tiep)",
                        n_re, n_them, (int)dyn_pred_.size(), dyn_pred_n_ct_);   // [CD2 25/11 A]
    }
  }
  addNeighborPred(tnow);   // [Luan van - M7a] sau cac muc re tiep; khong co hang xom thi khong lam gi
}

double SDFMap::dynPredMinDistObs(const Eigen::Vector3d& p, double t_abs) const {   // [Luan van - M7b S2]
  double dmin = 1e9;
  for (int i = 0; i < (int)dyn_pred_.size(); ++i)
    if (!dyn_pred_[i].nb) dmin = std::min(dmin, dynPredDist(i, p, t_abs));
  return dmin;
}

double SDFMap::dynPredMinDistReal(const Eigen::Vector3d& p, double t_abs) {   // [M7 24/12]
  const bool cu = dyn_unc_off_;
  dyn_unc_off_  = true;
  double dmin = 1e9;
  for (int i = 0; i < (int)dyn_pred_.size(); ++i)
    if (!dyn_pred_[i].xuyen) dmin = std::min(dmin, dynPredDist(i, p, t_abs));
  dyn_unc_off_ = cu;
  return dmin;
}

bool SDFMap::neighborAt(int k, double t_abs, Eigen::Vector3d& c) const {   // [Luan van - M7b]
  for (int i = 0; i < (int)dyn_pred_.size(); ++i)
    if (dyn_pred_[i].nb && dyn_pred_[i].id == 1000 + k) {
      Eigen::Vector3d half;
      int type;
      return dynPredAt(i, t_abs, c, half, type);
    }
  return false;
}

void SDFMap::neighborCallback(const nav_msgs::PathConstPtr& msg, int k) {   // [Luan van - M7a]
  if (k >= 0 && k < (int)nb_traj_.size() && !msg->poses.empty()) {
    nb_traj_[k] = msg;
    nb_rx_t_    = ros::Time::now().toSec();   // [M7 26/12]
  }
}

/* [Luan van - M7a] Moi UAV hang xom thanh mot muc du doan: tru ban kinh nb_radius_, nua cao nb_half_h_, vi tri lay
   dung theo quy dao no da phat (noi suy tuyen tinh giua cac mau; truoc mau dau / sau mau cuoi giu diem dau / cuoi:
   het quy dao thi hang xom treo tai diem cuoi). Khong vung bat dinh, khong phan xa o tuong / bien, khong dung nhau
   (nb = true). Gia dinh phi tap trung: quy dao hang xom coi la co dinh trong lan lap ke hoach nay. Them SAU cac muc
   re tiep nen A* duong toan cuc bo qua hang xom khi dyn_ct_global = false (cau hinh GD). */
void SDFMap::addNeighborPred(double tnow) {
  const double dt = 0.05;
  const int    n  = (int)std::ceil(mp_.dyn_pred_T_ / dt);
  for (size_t k = 0; k < nb_traj_.size(); ++k) {
    if (!nb_traj_[k]) continue;
    const auto& ps = nb_traj_[k]->poses;
    DynPred p;
    p.t0 = tnow; p.dt = dt; p.type = 3; p.nb = true; p.id = 1000 + (int)k;
    p.half = Eigen::Vector3d(mp_.nb_radius_, mp_.nb_radius_, mp_.nb_half_h_);
    size_t j = 0;
    for (int s = 0; s <= n; ++s) {
      const double t = tnow + s * dt;
      while (j + 1 < ps.size() && ps[j + 1].header.stamp.toSec() <= t) ++j;
      const auto& a = ps[j].pose.position;
      Eigen::Vector3d c(a.x, a.y, a.z);
      const double ta = ps[j].header.stamp.toSec();
      if (j + 1 < ps.size() && ta < t) {
        const auto&  b  = ps[j + 1].pose.position;
        const double tb = ps[j + 1].header.stamp.toSec();
        if (tb > ta) c += (t - ta) / (tb - ta) * (Eigen::Vector3d(b.x, b.y, b.z) - c);
      }
      p.c.push_back(c);
    }
    p.v0 = (p.c[1] - p.c[0]) / dt;
    dyn_pred_.push_back(p);
  }
}

bool SDFMap::dynPredAt(int i, double t_abs, Eigen::Vector3d& c, Eigen::Vector3d& half, int& type) const {
  if (i < 0 || i >= (int)dyn_pred_.size()) return false;
  const DynPred& p = dyn_pred_[i];
  const double s = std::max(0.0, (t_abs - p.t0) / p.dt);
  const int k = std::min((int)p.c.size() - 1, (int)std::floor(s));
  const double u = (k + 1 < (int)p.c.size()) ? s - k : 0.0;
  c = (k + 1 < (int)p.c.size()) ? Eigen::Vector3d((1.0 - u) * p.c[k] + u * p.c[k + 1]) : p.c.back();
  half = p.half; type = p.type;
  return true;
}

/* [CD2 13/11 huong 1] VUNG BAT DINH. Du doan gia dinh vat can giu nguyen toc do; neu no doi toc voi gia toc toi da
   a thi sau tau giay (tinh tu lan quan sat cuoi) vi tri that lech DOC HUONG CHUYEN DONG toi da 0.5 a tau^2, ve ca
   hai phia (nhanh len / cham lai). Tra ve huong u (don vi, nam ngang) va do keo dai moi phia
   e = min(0.5 a tau^2, tran). tau = 0 -> e = 0: vat can o hien tai dung kich thuoc that.
   Huong lay tu chinh duong du doan tai thoi diem do (sau phan xa huong co the da doi); doan do dung yen thi lay
   huong van toc ban dau; vat can chua tung chuyen dong -> khong keo dai (khong biet huong). */
bool SDFMap::dynPredUnc(int i, double t_abs, Eigen::Vector3d& u, double& e) const {
  if (dyn_unc_off_) return false;   // [M7 11/12] (b1) dang tat tam cho A* khan
  if (mp_.dyn_unc_acc_ <= 0.0 || mp_.dyn_unc_max_ <= 0.0) return false;
  if (i < 0 || i >= (int)dyn_pred_.size()) return false;
  if (dyn_pred_[i].nb) return false;   // [Luan van - M7a] UAV hang xom: quy dao biet truoc, khong vung bat dinh
  const DynPred& p   = dyn_pred_[i];
  const double   tau = t_abs - p.t0;
  if (tau <= 0.0) return false;
  e = std::min(0.5 * mp_.dyn_unc_acc_ * tau * tau, mp_.dyn_unc_max_);
  if (e < 1e-4) return false;
  u.setZero();
  if (p.c.size() >= 2) {
    const int k = std::min((int)p.c.size() - 2, (int)std::floor(tau / p.dt));
    u = p.c[k + 1] - p.c[k];
  }
  u(2) = 0.0;
  if (u.norm() < 1e-6) u = Eigen::Vector3d(p.v0(0), p.v0(1), 0.0);
  if (u.norm() < 1e-6) return false;
  u.normalize();
  return true;
}

/* Khoang cach CO DAU tu p toi mat vat can i tai t_abs (am = ben trong); hop: hop thang truc; tru:
   ban kinh half.x trong mat phang + chieu cao half.z. grad: dao ham theo p (huong ra xa).
   [CD2 13/11 huong 1] co vung bat dinh thi vat can la hinh QUET doc u trong [-e, e]: khoang cach toi hinh quet =
   khoang cach toi vat can dat tai diem gan p nhat tren doan do. Tru: diem do la hinh chieu cua p len doan (dung
   chinh xac). Hop di doc truc x / y: cong e vao nua canh truc do (chinh xac). Hop di cheo: tim tam phan (ham loi).
   [CD2 17/11 buoc 2] dyn_unc_iso: vat can co the RE, sai so sau tau giay <= 0.5 a tau^2 theo MOI huong nam ngang
   (gia toc bi chan boi a) -> vung bat dinh la hinh TRON ban kinh e, vat can = tong Minkowski cua hinh that voi
   dia nam ngang ban kinh e. Tru: ban kinh + e. Hop: khoang cach 2D co dau toi day chu nhat, tru e (hop bo tron
   goc), roi ghep voi chieu cao nhu tru. Ca hai chinh xac; e = 0 thi trung cong thuc cu. Chieu cao khong doi. */
double SDFMap::dynPredDist(int i, const Eigen::Vector3d& p, double t_abs, Eigen::Vector3d* grad) const {
  Eigen::Vector3d c, h;
  int type;
  if (!dynPredAt(i, t_abs, c, h, type)) return 1e9;
  /* [M7 15/12] Vat can dung tren san thi ben duoi khong co khe. Truoc day hop co mat day o z = 0: UAV bay thap (z 0,5)
     cat sau vao hinh chieu da no (nua canh + e toi 0,8 m) thi mat gan nhat la MAT DAY -> gradient f_d chi thang xuong ->
     quy dao chui duoi san (CD3 S2 h13, CD2 g4 h33; CD2 P2 z -1,73). Keo day hop xuong 50 m, giu nguyen mat tren: khoang
     cach / gradient chi con huong ngang hoac len qua dinh. Khong ap cho UAV hang xom (nb). */
  if (mp_.dyn_on_ground_ && !dyn_pred_[i].nb && c(2) - h(2) <= 0.1) {
    c(2) -= 25.0;
    h(2) += 25.0;
  }
  Eigen::Vector3d d = p - c;
  Eigen::Vector3d un;
  double          en;
  const bool unc = dynPredUnc(i, t_abs, un, en);
  if (unc && mp_.dyn_unc_iso_) {
    if (type == 3) {
      h(0) += en;                      // tru: roi xuong nhanh tru ben duoi voi ban kinh lon hon
    } else {
      const Eigen::Vector2d q2 = d.head<2>().cwiseAbs() - h.head<2>();
      const Eigen::Vector2d qp2 = q2.cwiseMax(0.0);
      const double out2 = qp2.norm();
      int m2; q2.maxCoeff(&m2);
      const double qr = out2 + std::min(q2(m2), 0.0) - en;   // khoang cach ngang co dau toi day da no e
      const double qz = std::abs(d(2)) - h(2);
      const double out = std::sqrt(std::pow(std::max(qr, 0.0), 2) + std::pow(std::max(qz, 0.0), 2));
      if (grad) {
        Eigen::Vector3d er(0, 0, 0);
        if (out2 > 1e-9) { er(0) = (d(0) >= 0 ? 1 : -1) * qp2(0) / out2; er(1) = (d(1) >= 0 ? 1 : -1) * qp2(1) / out2; }
        else er(m2) = d(m2) >= 0 ? 1.0 : -1.0;
        const Eigen::Vector3d ez(0, 0, d(2) >= 0.0 ? 1.0 : -1.0);
        if (out > 1e-9) *grad = (std::max(qr, 0.0) * er + std::max(qz, 0.0) * ez) / out;
        else *grad = (qr > qz) ? er : ez;
      }
      return out + std::min(std::max(qr, qz), 0.0);
    }
  } else if (unc) {
    if (type == 3) {
      d -= std::max(-en, std::min(en, d.dot(un))) * un;
    } else if (std::abs(un(0)) > 0.999) {
      h(0) += en;
    } else if (std::abs(un(1)) > 0.999) {
      h(1) += en;
    } else {
      auto f = [&](double s) {
        const Eigen::Vector3d q = (d - s * un).cwiseAbs() - h;
        return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
      };
      double lo = -en, hi = en;
      for (int it = 0; it < 16; ++it) {
        const double m1 = lo + (hi - lo) / 3.0, m2 = hi - (hi - lo) / 3.0;
        if (f(m1) <= f(m2)) hi = m2; else lo = m1;
      }
      d -= 0.5 * (lo + hi) * un;
    }
  }
  if (type == 3) {
    const double rxy = d.head<2>().norm();
    const double qr = rxy - h(0), qz = std::abs(d(2)) - h(2);
    const double out = std::sqrt(std::pow(std::max(qr, 0.0), 2) + std::pow(std::max(qz, 0.0), 2));
    const double dist = out + std::min(std::max(qr, qz), 0.0);
    if (grad) {
      const Eigen::Vector3d er = rxy > 1e-6 ? Eigen::Vector3d(d(0) / rxy, d(1) / rxy, 0.0) : Eigen::Vector3d(1, 0, 0);
      const Eigen::Vector3d ez(0, 0, d(2) >= 0.0 ? 1.0 : -1.0);
      if (out > 1e-9) *grad = (std::max(qr, 0.0) * er + std::max(qz, 0.0) * ez) / out;
      else *grad = (qr > qz) ? er : ez;
    }
    return dist;
  }
  const Eigen::Vector3d q = d.cwiseAbs() - h;
  const Eigen::Vector3d qp = q.cwiseMax(0.0);
  const double out = qp.norm();
  int m; q.maxCoeff(&m);
  const double dist = out + std::min(q(m), 0.0);
  if (grad) {
    Eigen::Vector3d sg(d(0) >= 0 ? 1 : -1, d(1) >= 0 ? 1 : -1, d(2) >= 0 ? 1 : -1);
    if (out > 1e-9) *grad = sg.cwiseProduct(qp) / out;
    else { grad->setZero(); (*grad)(m) = sg(m); }
  }
  return dist;
}

double SDFMap::rawObstacleDist(const Eigen::Vector3d& pos, double r_max) {   // [CD2 09/11]
  Eigen::Vector3i c;
  posToIndex(pos, c);
  const int    n   = int(std::ceil(r_max / mp_.resolution_));
  const double h   = 0.5 * mp_.resolution_;
  double       d2m = r_max * r_max;
  for (int x = -n; x <= n; ++x)
    for (int y = -n; y <= n; ++y)
      for (int z = -n; z <= n; ++z) {
        Eigen::Vector3i id = c + Eigen::Vector3i(x, y, z);
        if (!isInMap(id)) continue;
        const int a = toAddress(id);
        // o chiem that: dam may (nhanh cloud) hoac log-odds (nhanh anh do sau)
        if (!md_.occupancy_buffer_raw_[a] && md_.occupancy_buffer_[a] <= mp_.min_occupancy_log_) continue;
        Eigen::Vector3d ctr;
        indexToPos(id, ctr);
        const Eigen::Vector3d g = ((pos - ctr).cwiseAbs().array() - h).max(0.0).matrix();   // toi mat hop
        d2m = std::min(d2m, g.squaredNorm());
      }
  return std::sqrt(d2m);
}

double SDFMap::dynPredMinDist(const Eigen::Vector3d& p, double t_abs, bool cho_toan_cuc) const {
  double dmin = 1e9;
  const int n = (cho_toan_cuc && !mp_.dyn_ct_global_) ? std::min(dyn_pred_n_ct_, (int)dyn_pred_.size()) : (int)dyn_pred_.size();   // [CD2 25/11 A]
  for (int i = 0; i < n; ++i) dmin = std::min(dmin, dynPredDist(i, p, t_abs));
  return dmin;
}

void SDFMap::markDynSweep() {
  if (mp_.dyn_sweep_T_ < 0.0 || dyn_objs_.empty()) return;
  ++cot_tem_;   // [M7 24/12]
  const double tnow = ros::Time::now().toSec();
  const double infl = (mp_.dyn_sweep_inflate_ >= 0.0) ? mp_.dyn_sweep_inflate_
                                                      : mp_.obstacles_inflation_;
  Eigen::Vector3i lo, hi;
  posToIndex(md_.camera_pos_ - mp_.local_update_range_, lo);
  posToIndex(md_.camera_pos_ + mp_.local_update_range_, hi);
  boundIndex(lo);
  boundIndex(hi);

  for (const auto& kv : dyn_objs_) {
    const DynObjState& o = kv.second;
    if (tnow - o.t > 0.5) continue;                        // mat tin: khong ve
    const Eigen::Vector3d d = o.has_v ? Eigen::Vector3d(o.v * mp_.dyn_sweep_T_)
                                      : Eigen::Vector3d::Zero();
    const double hx = 0.5 * o.scale(0) + infl, hy = 0.5 * o.scale(1) + infl;
    const double rr = 0.5 * o.scale(0) + infl;              // ban kinh tru
    const double z0 = o.c(2) - 0.5 * o.scale(2) - infl, z1 = o.c(2) + 0.5 * o.scale(2) + infl;
    const int nstep = std::max(1, (int)std::ceil(d.head<2>().norm() / mp_.resolution_));

    /* [CD2 25/10] Du doan biet tuong. Van toc khong doi dua vet quet XUYEN tuong (I4-R3 hat 1:
       hop di vao khung cua D, vet quet ke tiep sang phong ben kia, UAV vao cua dung luc hop bat
       nguoc lai -> cham). Neu bat dyn_reflect_: di tung buoc do phan giai doc duong du doan; than
       vat can (DUNG kich thuoc, chua phinh) cham o vat can tinh (luoi CHUA phinh, de vat can chay
       sat tuong khong bi phan xa nham) thi dao chieu nhu obj_generator, ve tiep phan thoi gian
       con lai. Toi da 2 lan phan xa; ket ca hai phia thi dung. */
    std::vector<Eigen::Vector3d> tam;                      // cac vi tri tam can ve
    if (mp_.dyn_reflect_ && o.has_v && d.head<2>().norm() > 1e-3) {
      /* Nhanh dam may diem (mo phong) CHI ghi luoi DA PHINH, luoi chua phinh (getOccupancy) luon
         trong -> ban dau (25/10) phan xa khong bao gio chay. Dung luoi da phinh nhung THU NHO than
         vat can dung bang do phinh: than thu nho cham vung phinh <=> than that cham tuong (vat can
         chay doc cach tuong 0.15 m nhu I3T khong bi phan xa nham). Bo qua o chi do vet quet. */
      auto cham_tinh = [&](const Eigen::Vector3d& c) { return footHitsStatic(o, c); };
      Eigen::Vector3d u = Eigen::Vector3d(d(0), d(1), 0.0).normalized(), cs = o.c;
      double con = d.head<2>().norm();
      int n_px = 0;
      tam.push_back(cs);
      while (con > 1e-6) {
        const double ds = std::min(mp_.resolution_, con);
        Eigen::Vector3d nx = cs + u * ds;
        if (cham_tinh(nx)) {
          if (++n_px > 2) break;
          ROS_INFO_THROTTLE(1.0, "[CD2] du doan vat can %d cham vat can tinh tai (%.2f, %.2f) -> phan xa", kv.first, nx(0), nx(1));
          u = -u;
          nx = cs + u * ds;
          if (cham_tinh(nx)) break;
        }
        cs = nx;
        con -= ds;
        tam.push_back(cs);
      }
    } else {
      for (int k = 0; k <= nstep; ++k) tam.push_back(o.c + d * (double(k) / nstep));
    }

    std::unordered_set<long> cols;                         // o (ix, iy) bi chiem
    Eigen::Vector3i id;
    for (const Eigen::Vector3d& cs : tam) {
      for (double x = cs(0) - hx; x <= cs(0) + hx + 1e-9; x += mp_.resolution_)
        for (double y = cs(1) - hy; y <= cs(1) + hy + 1e-9; y += mp_.resolution_) {
          if (o.type == 3 && (x - cs(0)) * (x - cs(0)) + (y - cs(1)) * (y - cs(1)) > rr * rr) continue;
          posToIndex(Eigen::Vector3d(x, y, cs(2)), id);
          if (id(0) < lo(0) || id(0) > hi(0) || id(1) < lo(1) || id(1) > hi(1)) continue;
          cols.insert((long)id(0) * 100000L + id(1));
        }
    }
    if (cols.empty()) continue;

    Eigen::Vector3i iz0, iz1;
    posToIndex(Eigen::Vector3d(o.c(0), o.c(1), z0), iz0);
    posToIndex(Eigen::Vector3d(o.c(0), o.c(1), z1), iz1);
    const int za = std::max(iz0(2), lo(2)), zb = std::min(iz1(2), hi(2));
    for (long key : cols) {
      int ix = (int)(key / 100000L), iy = (int)(key % 100000L);  // toAddress can int&
      for (int iz = za; iz <= zb; ++iz) {
        const int a = toAddress(ix, iy, iz);
        // [CD2] o nay TRONG truoc khi ve vet quet => chi do vat can dong
        if (md_.occupancy_buffer_inflate_[a] == 0) {
          md_.dyn_only_buffer_[a] = 1;
          if (mp_.keep_memory_) md_.dyn_marked_.push_back(Eigen::Vector3i(ix, iy, iz));   // [CD1]
        }
        md_.occupancy_buffer_inflate_[a] = 1;
      }
      md_.local_bound_min_(0) = std::min(md_.local_bound_min_(0), ix);
      md_.local_bound_min_(1) = std::min(md_.local_bound_min_(1), iy);
      md_.local_bound_max_(0) = std::max(md_.local_bound_max_(0), ix);
      md_.local_bound_max_(1) = std::max(md_.local_bound_max_(1), iy);
    }
    md_.local_bound_min_(2) = std::min(md_.local_bound_min_(2), za);
    md_.local_bound_max_(2) = std::max(md_.local_bound_max_(2), zb);
  }
}

/* [CD2] San ao + tran ao.
 *
 * Truoc day hai thu nay nam trong clearAndInflateLocalMap(), ma ham do CHI
 * duoc goi tu updateOccupancyCallback() — nhanh anh do sau. Cau hinh dang chay
 * dung nhanh cloudCallback(), nen ca tran ao LAN san ao deu KHONG BAO GIO chay.
 * Do la ly do ghi chu M3 ket luan "tran ao khong hieu luc nen P2 == P0".
 * Tach ra day de goi duoc tu ca hai nhanh. */
void SDFMap::applyVirtualBounds() {
  updateDynPred();  // [CD2 P3] truoc vet quet: chi doc vat can TINH (vet quet chu ky truoc da duoc xoa)
  markDynSweep();   // [CD2] P2 — truoc san/tran vi no co the noi rong local_bound_
  // San ao: danh dau MOI o tu day ban do len toi virtual_floor_height_.
  // Khac tran ao (chi mot lop): mot lop don o duoi de bi lot qua.
  if (mp_.virtual_floor_height_ > mp_.map_origin_(2)) {
    int floor_id = floor((mp_.virtual_floor_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_);
    floor_id = min(max(floor_id, 0), mp_.map_voxel_num_(2) - 1);
    for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
      for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
        for (int z = 0; z <= floor_id; ++z)
          { md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 1;
            md_.dyn_only_buffer_[toAddress(x, y, z)] = 0; }   // [CD2] san la vat can that
  }

  // Tran ao: gioi han do cao bay.
  if (mp_.virtual_ceil_height_ > -0.5) {
    int ceil_id = floor((mp_.virtual_ceil_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_);
    ceil_id = min(max(ceil_id, 0), mp_.map_voxel_num_(2) - 1);
    for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
      for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      { md_.occupancy_buffer_inflate_[toAddress(x, y, ceil_id)] = 1;
        md_.dyn_only_buffer_[toAddress(x, y, ceil_id)] = 0; }   // [CD2]
  }
}

void SDFMap::visCallback(const ros::TimerEvent& /*event*/) {
  publishMap();
  publishMapInflate(false);
  if (mp_.keep_memory_) {   // [CD1] ve toan bo tri nho, 1 lan/giay (vis timer 20 Hz)
    static int k = 0;
    if (++k >= 20) { k = 0; publishMemory(); }
  }
  // publishUpdateRange();
  // publishESDF();

  // publishUnknown();
  // publishDepth();
}

void SDFMap::updateOccupancyCallback(const ros::TimerEvent& /*event*/) {
  if (!md_.occ_need_update_) return;

  /* update occupancy */
  ros::Time t1, t2;
  t1 = ros::Time::now();

  projectDepthImage();
  raycastProcess();

  if (md_.local_updated_) clearAndInflateLocalMap();

  t2 = ros::Time::now();

  md_.fuse_time_ += (t2 - t1).toSec();
  md_.max_fuse_time_ = max(md_.max_fuse_time_, (t2 - t1).toSec());

  if (mp_.show_occ_time_)
    ROS_WARN("Fusion: cur t = %lf, avg t = %lf, max t = %lf", (t2 - t1).toSec(),
             md_.fuse_time_ / md_.update_num_, md_.max_fuse_time_);

  md_.occ_need_update_ = false;
  if (md_.local_updated_) md_.esdf_need_update_ = true;
  md_.local_updated_ = false;
}

void SDFMap::updateESDFCallback(const ros::TimerEvent& /*event*/) {
  /* [M7b 08/12] Cam bien mo phong (pcl_render_node) KHONG phat gi khi trong 5 m khong co diem -> cloudCallback khong
     chay -> du doan vat can dong + hang xom dong bang. empty_cloud_pred: qua 0,15 s chua lam moi thi lam moi o day. */
  if (mp_.empty_cloud_pred_ && ros::Time::now().toSec() - last_pred_t_ > 0.15) updateDynPred();
  if (!md_.esdf_need_update_) return;

  /* esdf */
  ros::Time t1, t2;
  t1 = ros::Time::now();

  updateESDF3d();

  t2 = ros::Time::now();

  md_.esdf_time_ += (t2 - t1).toSec();
  md_.max_esdf_time_ = max(md_.max_esdf_time_, (t2 - t1).toSec());

  if (mp_.show_esdf_time_)
    ROS_WARN("ESDF: cur t = %lf, avg t = %lf, max t = %lf", (t2 - t1).toSec(),
             md_.esdf_time_ / md_.update_num_, md_.max_esdf_time_);

  md_.esdf_need_update_ = false;
}

void SDFMap::depthPoseCallback(const sensor_msgs::ImageConstPtr& img,
                               const geometry_msgs::PoseStampedConstPtr& pose) {
  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  // std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

  /* get pose */
  md_.camera_pos_(0) = pose->pose.position.x;
  md_.camera_pos_(1) = pose->pose.position.y;
  md_.camera_pos_(2) = pose->pose.position.z;
  md_.camera_q_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
                                     pose->pose.orientation.y, pose->pose.orientation.z);
  if (isInMap(md_.camera_pos_)) {
    md_.has_odom_ = true;
    md_.update_num_ += 1;
    md_.occ_need_update_ = true;
  } else {
    md_.occ_need_update_ = false;
  }
}

void SDFMap::odomCallback(const nav_msgs::OdometryConstPtr& odom) {
  if (md_.has_first_depth_) return;

  md_.camera_pos_(0) = odom->pose.pose.position.x;
  md_.camera_pos_(1) = odom->pose.pose.position.y;
  md_.camera_pos_(2) = odom->pose.pose.position.z;

  md_.has_odom_ = true;
}

void SDFMap::cloudCallback(const sensor_msgs::PointCloud2ConstPtr& img) {

  pcl::PointCloud<pcl::PointXYZ> latest_cloud;
  pcl::fromROSMsg(*img, latest_cloud);

  md_.has_cloud_ = true;

  if (!md_.has_odom_) {
    // std::cout << "no odom!" << std::endl;
    return;
  }

  /* [M7b 08/12] Dam may rong (bai thoang, khong vat can tinh trong tam cam bien 5 m) -> ham return truoc
     applyVirtualBounds() -> updateDynPred() KHONG chay -> du doan vat can dong + UAV hang xom DONG BANG o lan
     cuoi con thay vat can tinh. Kich ban khe hep: sau khe f_F keo UAV ve o doi hinh tinh tu vi tri hang xom cu.
     empty_cloud_pred = true: van lam moi du doan (chi updateDynPred, khong dung ban do). */
  if (latest_cloud.points.size() == 0) {
    if (mp_.empty_cloud_pred_) updateDynPred();
    return;
  }

  if (isnan(md_.camera_pos_(0)) || isnan(md_.camera_pos_(1)) || isnan(md_.camera_pos_(2))) return;

  /* [CD1] Giu tri nho: KHONG xoa vat can tinh da thay. Cam bien mo phong chi thay vat can
     tinh (vat can dong den qua /dynamic/obj), nen o da chiem khong bao gio cu. Chi xoa dung
     cac o vet quet vat can dong da ve o chu ky truoc, va noi local_bound_ de ESDF tinh lai. */
  Eigen::Vector3i clr_min(INT_MAX, INT_MAX, INT_MAX), clr_max(INT_MIN, INT_MIN, INT_MIN);
  if (mp_.keep_memory_) {
    for (const Eigen::Vector3i& id : md_.dyn_marked_) {
      const int a = toAddress(id);
      if (!md_.dyn_only_buffer_[a]) continue;
      md_.occupancy_buffer_inflate_[a] = 0;
      md_.dyn_only_buffer_[a]          = 0;
      clr_min = clr_min.cwiseMin(id);
      clr_max = clr_max.cwiseMax(id);
    }
    md_.dyn_marked_.clear();
  } else {
    this->resetBuffer(md_.camera_pos_ - mp_.local_update_range_,
                      md_.camera_pos_ + mp_.local_update_range_);
  }

  pcl::PointXYZ pt;
  Eigen::Vector3d p3d, p3d_inf;

  int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
  int inf_step_z = 1;

  double max_x, max_y, max_z, min_x, min_y, min_z;

  min_x = mp_.map_max_boundary_(0);
  min_y = mp_.map_max_boundary_(1);
  min_z = mp_.map_max_boundary_(2);

  max_x = mp_.map_min_boundary_(0);
  max_y = mp_.map_min_boundary_(1);
  max_z = mp_.map_min_boundary_(2);

  for (size_t i = 0; i < latest_cloud.points.size(); ++i) {
    pt = latest_cloud.points[i];
    p3d(0) = pt.x, p3d(1) = pt.y, p3d(2) = pt.z;

    /* point inside update range */
    Eigen::Vector3d devi = p3d - md_.camera_pos_;
    Eigen::Vector3i inf_pt;

    if (fabs(devi(0)) < mp_.local_update_range_(0) && fabs(devi(1)) < mp_.local_update_range_(1) &&
        fabs(devi(2)) < mp_.local_update_range_(2)) {

      /* [CD2 09/11] danh dau o chua diem (chua phinh) cho rawObstacleDist */
      posToIndex(p3d, inf_pt);
      if (isInMap(inf_pt)) md_.occupancy_buffer_raw_[toAddress(inf_pt)] = 1;

      /* inflate the point */
      for (int x = -inf_step; x <= inf_step; ++x)
        for (int y = -inf_step; y <= inf_step; ++y)
          for (int z = -inf_step_z; z <= inf_step_z; ++z) {

            p3d_inf(0) = pt.x + x * mp_.resolution_;
            p3d_inf(1) = pt.y + y * mp_.resolution_;
            p3d_inf(2) = pt.z + z * mp_.resolution_;

            max_x = max(max_x, p3d_inf(0));
            max_y = max(max_y, p3d_inf(1));
            max_z = max(max_z, p3d_inf(2));

            min_x = min(min_x, p3d_inf(0));
            min_y = min(min_y, p3d_inf(1));
            min_z = min(min_z, p3d_inf(2));

            posToIndex(p3d_inf, inf_pt);

            if (!isInMap(inf_pt)) continue;

            int idx_inf = toAddress(inf_pt);

            md_.occupancy_buffer_inflate_[idx_inf] = 1;
          }
    }
  }

  min_x = min(min_x, md_.camera_pos_(0));
  min_y = min(min_y, md_.camera_pos_(1));
  min_z = min(min_z, md_.camera_pos_(2));

  max_x = max(max_x, md_.camera_pos_(0));
  max_y = max(max_y, md_.camera_pos_(1));
  max_z = max(max_z, md_.camera_pos_(2));

  max_z = max(max_z, mp_.ground_height_);

  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);

  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);
  if (clr_min(0) <= clr_max(0)) {   // [CD1] co o vet quet vua xoa
    md_.local_bound_min_ = md_.local_bound_min_.cwiseMin(clr_min);
    md_.local_bound_max_ = md_.local_bound_max_.cwiseMax(clr_max);
  }

  applyVirtualBounds();   // [CD2] nhanh cloudCallback cung phai dat san/tran
  md_.esdf_need_update_ = true;
}

void SDFMap::publishMap() {
  // pcl::PointXYZ pt;
  // pcl::PointCloud<pcl::PointXYZ> cloud;

  // Eigen::Vector3i min_cut = md_.local_bound_min_ -
  //     Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  // Eigen::Vector3i max_cut = md_.local_bound_max_ +
  //     Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);

  // boundIndex(min_cut);
  // boundIndex(max_cut);

  // for (int x = min_cut(0); x <= max_cut(0); ++x)
  //   for (int y = min_cut(1); y <= max_cut(1); ++y)
  //     for (int z = min_cut(2); z <= max_cut(2); ++z) {

  //       if (md_.occupancy_buffer_[toAddress(x, y, z)] <= mp_.min_occupancy_log_) continue;

  //       Eigen::Vector3d pos;
  //       indexToPos(Eigen::Vector3i(x, y, z), pos);
  //       if (pos(2) > mp_.visualization_truncate_height_) continue;

  //       pt.x = pos(0);
  //       pt.y = pos(1);
  //       pt.z = pos(2);
  //       cloud.points.push_back(pt);
  //     }

  // cloud.width = cloud.points.size();
  // cloud.height = 1;
  // cloud.is_dense = true;
  // cloud.header.frame_id = mp_.frame_id_;

  // sensor_msgs::PointCloud2 cloud_msg;
  // pcl::toROSMsg(cloud, cloud_msg);
  // map_pub_.publish(cloud_msg);

  // ROS_INFO("pub map");

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  int lmm = mp_.local_map_margin_ / 2;
  min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
  max_cut += Eigen::Vector3i(lmm, lmm, lmm);

  boundIndex(min_cut);
  boundIndex(max_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z) {
        if (md_.occupancy_buffer_inflate_[toAddress(x, y, z)] == 0) continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (pos(2) > mp_.visualization_truncate_height_) continue;

        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_pub_.publish(cloud_msg);
}

/* [CD1] Chi de quan sat: moi o vat can TINH dang co trong ban do (ca vung UAV da roi xa).
   /sdf_map/occupancy_inflate chi ve vung cuc bo nen khong thay duoc tri nho. */
void SDFMap::publishMemory() {
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (int x = 0; x < mp_.map_voxel_num_(0); ++x)
    for (int y = 0; y < mp_.map_voxel_num_(1); ++y)
      for (int z = 0; z < mp_.map_voxel_num_(2); ++z) {
        const int a = toAddress(x, y, z);
        if (md_.occupancy_buffer_inflate_[a] == 0 || md_.dyn_only_buffer_[a]) continue;
        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (pos(2) > mp_.visualization_truncate_height_ || pos(2) < 0.05) continue;   // bo tran, san
        cloud.push_back(pcl::PointXYZ(pos(0), pos(1), pos(2)));
      }
  cloud.width           = cloud.points.size();
  cloud.height          = 1;
  cloud.is_dense        = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  memory_pub_.publish(msg);
}

void SDFMap::publishMapInflate(bool all_info) {
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  if (all_info) {
    int lmm = mp_.local_map_margin_;
    min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
    max_cut += Eigen::Vector3i(lmm, lmm, lmm);
  }

  boundIndex(min_cut);
  boundIndex(max_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z) {
        if (md_.occupancy_buffer_inflate_[toAddress(x, y, z)] == 0) continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (pos(2) > mp_.visualization_truncate_height_) continue;

        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_inf_pub_.publish(cloud_msg);

  // ROS_INFO("pub map");
}

void SDFMap::publishUnknown() {
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  boundIndex(max_cut);
  boundIndex(min_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z) {

        if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.clamp_min_log_ - 1e-3) {
          Eigen::Vector3d pos;
          indexToPos(Eigen::Vector3i(x, y, z), pos);
          if (pos(2) > mp_.visualization_truncate_height_) continue;

          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud.push_back(pt);
        }
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;

  // auto sz = max_cut - min_cut;
  // std::cout << "unknown ratio: " << cloud.width << "/" << sz(0) * sz(1) * sz(2) << "="
  //           << double(cloud.width) / (sz(0) * sz(1) * sz(2)) << std::endl;

  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  unknown_pub_.publish(cloud_msg);
}

void SDFMap::publishDepth() {
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  for (int i = 0; i < md_.proj_points_cnt; ++i) {
    pt.x = md_.proj_points_[i][0];
    pt.y = md_.proj_points_[i][1];
    pt.z = md_.proj_points_[i][2];
    cloud.push_back(pt);
  }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;

  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  depth_pub_.publish(cloud_msg);
}

void SDFMap::publishUpdateRange() {
  Eigen::Vector3d esdf_min_pos, esdf_max_pos, cube_pos, cube_scale;
  visualization_msgs::Marker mk;
  indexToPos(md_.local_bound_min_, esdf_min_pos);
  indexToPos(md_.local_bound_max_, esdf_max_pos);

  cube_pos = 0.5 * (esdf_min_pos + esdf_max_pos);
  cube_scale = esdf_max_pos - esdf_min_pos;
  mk.header.frame_id = mp_.frame_id_;
  mk.header.stamp = ros::Time::now();
  mk.type = visualization_msgs::Marker::CUBE;
  mk.action = visualization_msgs::Marker::ADD;
  mk.id = 0;

  mk.pose.position.x = cube_pos(0);
  mk.pose.position.y = cube_pos(1);
  mk.pose.position.z = cube_pos(2);

  mk.scale.x = cube_scale(0);
  mk.scale.y = cube_scale(1);
  mk.scale.z = cube_scale(2);

  mk.color.a = 0.3;
  mk.color.r = 1.0;
  mk.color.g = 0.0;
  mk.color.b = 0.0;

  mk.pose.orientation.w = 1.0;
  mk.pose.orientation.x = 0.0;
  mk.pose.orientation.y = 0.0;
  mk.pose.orientation.z = 0.0;

  update_range_pub_.publish(mk);
}

void SDFMap::publishESDF() {
  double dist;
  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::PointXYZI pt;

  const double min_dist = 0.0;
  const double max_dist = 3.0;

  Eigen::Vector3i min_cut = md_.local_bound_min_ -
      Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  Eigen::Vector3i max_cut = md_.local_bound_max_ +
      Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  boundIndex(min_cut);
  boundIndex(max_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y) {

      Eigen::Vector3d pos;
      indexToPos(Eigen::Vector3i(x, y, 1), pos);
      pos(2) = mp_.esdf_slice_height_;

      dist = getDistance(pos);
      dist = min(dist, max_dist);
      dist = max(dist, min_dist);

      pt.x = pos(0);
      pt.y = pos(1);
      pt.z = -0.2;
      pt.intensity = (dist - min_dist) / (max_dist - min_dist);
      cloud.push_back(pt);
    }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);

  esdf_pub_.publish(cloud_msg);

  // ROS_INFO("pub esdf");
}

void SDFMap::getSliceESDF(const double height, const double res, const Eigen::Vector4d& range,
                          vector<Eigen::Vector3d>& slice, vector<Eigen::Vector3d>& grad, int sign) {
  double dist;
  Eigen::Vector3d gd;
  for (double x = range(0); x <= range(1); x += res)
    for (double y = range(2); y <= range(3); y += res) {

      dist = this->getDistWithGradTrilinear(Eigen::Vector3d(x, y, height), gd);
      slice.push_back(Eigen::Vector3d(x, y, dist));
      grad.push_back(gd);
    }
}

void SDFMap::checkDist() {
  for (int x = 0; x < mp_.map_voxel_num_(0); ++x)
    for (int y = 0; y < mp_.map_voxel_num_(1); ++y)
      for (int z = 0; z < mp_.map_voxel_num_(2); ++z) {
        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);

        Eigen::Vector3d grad;
        double dist = getDistWithGradTrilinear(pos, grad);

        if (fabs(dist) > 10.0) {
        }
      }
}

bool SDFMap::odomValid() { return md_.has_odom_; }

bool SDFMap::hasDepthObservation() { return md_.has_first_depth_; }

double SDFMap::getResolution() { return mp_.resolution_; }

Eigen::Vector3d SDFMap::getOrigin() { return mp_.map_origin_; }

int SDFMap::getVoxelNum() {
  return mp_.map_voxel_num_[0] * mp_.map_voxel_num_[1] * mp_.map_voxel_num_[2];
}

void SDFMap::getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size) {
  ori = mp_.map_origin_, size = mp_.map_size_;
}

void SDFMap::getSurroundPts(const Eigen::Vector3d& pos, Eigen::Vector3d pts[2][2][2],
                            Eigen::Vector3d& diff) {
  if (!isInMap(pos)) {
    // cout << "pos invalid for interpolation." << endl;
  }

  /* interpolation position */
  Eigen::Vector3d pos_m = pos - 0.5 * mp_.resolution_ * Eigen::Vector3d::Ones();
  Eigen::Vector3i idx;
  Eigen::Vector3d idx_pos;

  posToIndex(pos_m, idx);
  indexToPos(idx, idx_pos);
  diff = (pos - idx_pos) * mp_.resolution_inv_;

  for (int x = 0; x < 2; x++) {
    for (int y = 0; y < 2; y++) {
      for (int z = 0; z < 2; z++) {
        Eigen::Vector3i current_idx = idx + Eigen::Vector3i(x, y, z);
        Eigen::Vector3d current_pos;
        indexToPos(current_idx, current_pos);
        pts[x][y][z] = current_pos;
      }
    }
  }
}

void SDFMap::depthOdomCallback(const sensor_msgs::ImageConstPtr& img,
                               const nav_msgs::OdometryConstPtr& odom) {
  /* get pose */
  md_.camera_pos_(0) = odom->pose.pose.position.x;
  md_.camera_pos_(1) = odom->pose.pose.position.y;
  md_.camera_pos_(2) = odom->pose.pose.position.z;
  md_.camera_q_ = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x,
                                     odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);

  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  md_.occ_need_update_ = true;
}

void SDFMap::depthCallback(const sensor_msgs::ImageConstPtr& img) {
  std::cout << "depth: " << img->header.stamp << std::endl;
}

void SDFMap::poseCallback(const geometry_msgs::PoseStampedConstPtr& pose) {
  std::cout << "pose: " << pose->header.stamp << std::endl;

  md_.camera_pos_(0) = pose->pose.position.x;
  md_.camera_pos_(1) = pose->pose.position.y;
  md_.camera_pos_(2) = pose->pose.position.z;
}

// SDFMap
