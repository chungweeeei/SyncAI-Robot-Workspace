#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Eigen>

using PointType = pcl::PointXYZINormal;
using CloudType = pcl::PointCloud<PointType>;
using PointVec = std::vector<PointType, Eigen::aligned_allocator<PointType>>;

using M3D = Eigen::Matrix3d;
using V3D = Eigen::Vector3d;
using V4D = Eigen::Vector4d;

template <typename T>
using Vec = std::vector<T>;

bool esti_plane(PointVec & points, const double & thresh, V4D & out);

float sq_dist(const PointType & p1, const PointType & p2);

// A copy of `inp` moved by the rigid transform (r, t)
CloudType::Ptr transformCloud(const CloudType::Ptr & inp, const M3D & r, const V3D & t);

struct Config
{
  int lidar_filter_num = 3;
  double lidar_min_range = 0.5;
  double lidar_max_range = 20.0;
  double scan_resolution = 0.25;
  double map_resolution = 0.2;

  // The local map (IVoxMap): grid edge in metres, LRU capacity in grids, and the grids a
  // nearest search looks in (0, 6, 18 or 26 neighbours). Upstream Point-LIO's values.
  double map_grid_resolution = 2.0;
  int map_capacity = 1000000;
  int map_nearby = 6;
  // Seconds a map voxel may go without a scan point landing in it before its point is dropped
  // (IVoxMap::forgetUnseen); 0 = never.
  double map_forget_after = 0.0;

  // Point-LIO output model: omg/acc are random-walk states, these drive them.
  double gyr_cov_output = 1000.0;
  double acc_cov_output = 500.0;
  double b_gyr_cov = 0.0001;
  double b_acc_cov = 0.0001;
  // IMU treated as a measurement (not an input) in the output model.
  double imu_meas_omg_cov = 0.1;
  double imu_meas_acc_cov = 0.1;
  // Saturation thresholds: axes at/over these are dropped from the IMU update.
  // satu_gyro in rad/s; satu_acc in m/s^2 AFTER imu_acc_scale is applied.
  // Each robot model sets its own (params/models/). These defaults are the
  // G23's -- satu_acc just under the MID360 IMU's clip, g23.yaml has the
  // numbers -- and what test_fixed_gravity runs on.
  double satu_gyro = 35.0;
  double satu_acc = 39.0;

  double lidar_meas_cov = 0.01;
  double plane_thr = 0.1;
  // A same-timestamp point group larger than this is split into sequential
  // chunks (equivalent for independent noise) to bound the m x m solve.
  int batch_max_points = 500;

  int imu_init_num = 20;
  int near_search_num = 5;
  bool gravity_align = true;
  // Initial covariance of the gravity state g (m^2/s^4 per axis). g has no
  // process noise, so at 0 it is never corrected: 9.81 along the direction
  // the static init found, for good, and the accelerometer bias takes what
  // the updates would otherwise push into |g| (the README's "Gravity and the
  // accelerometer's clip" has the drift the port's 1e-4 gave).
  double gravity_init_cov = 0.0;
  bool esti_il = false;
  M3D r_il = M3D::Identity();
  V3D t_il = V3D::Zero();
};

struct IMUData
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  V3D acc;
  V3D gyro;
  double time;
  IMUData() = default;
  IMUData(const V3D & a, const V3D & g, double & t) : acc(a), gyro(g), time(t) {}
};

struct SyncPackage
{
  Vec<IMUData> imus;
  CloudType::Ptr cloud;
  // The same scan decimated by dense_filter_num instead of lidar_filter_num
  // (a superset of `cloud`'s points), or `cloud` itself when the dense output
  // is off. Never seen by the filter: only deskewed and published for
  // mapping (body_cloud_dense), so the LIO solution does not depend on it.
  CloudType::Ptr dense_cloud;
  double cloud_start_time = 0.0;
  double cloud_end_time = 0.0;
};
