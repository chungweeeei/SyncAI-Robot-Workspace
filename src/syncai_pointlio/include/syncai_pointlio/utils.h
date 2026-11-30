#pragma once
#include <builtin_interfaces/msg/time.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

#include <string>
#include <vector>

#include "syncai_pointlio/map_builder/commons.h"

// A lidar message into the clouds the node buffers: the two converters, one
// per message type, and the stamp helpers. No rclcpp, so
// test/test_cloud_convert.cpp runs them on messages it builds.
namespace syncai_pointlio
{

// Which points of a message are kept. Both converters decimate by RAW point
// index, before any other test, so what the filter sees does not change with
// the dense output or with which points a range test removes.
struct DecimateOptions
{
  // Every filter_num-th raw point goes into the filter's cloud (and
  // body_cloud). Under 1 is read as 1.
  int filter_num = 1;
  // Every dense_filter_num-th raw point goes into the dense cloud
  // (body_cloud_dense), taken in the same pass; when filter_num is a multiple
  // of it, the filter's points are a subset. <= 0 or >= filter_num: no dense
  // cloud of its own.
  int dense_filter_num = 0;
  // Points nearer than min_range or farther than max_range are dropped, m
  double min_range = 0.5;
  double max_range = 20.0;
};

struct ConvertedCloud
{
  // The filter's cloud. Never null; empty when no point was kept.
  CloudType::Ptr cloud;
  // The dense cloud, or `cloud` itself when there is none of its own
  CloudType::Ptr dense;
  // Each point's absolute time, s, index for index with cloud / dense. Only
  // from a PointCloud2 that has the time field asked for; empty otherwise
  // (dense_times also when `dense` is `cloud`).
  std::vector<double> times;
  std::vector<double> dense_times;
  // Each point of `cloud`'s source field value, index for index. Only from a
  // PointCloud2 that has the integer field asked for; empty otherwise.
  std::vector<long> sources;
};

// Livox CustomMsg: each point's curvature is its offset into the scan, ms,
// from the message's own offset_time. Only points of lines 0-3 with a tag the
// driver calls a good return are kept.
ConvertedCloud livox2PCL(
  const livox_ros_driver2::msg::CustomMsg & msg, const DecimateOptions & options);

// sensor_msgs/PointCloud2: x / y / z as float32, intensity when the cloud has
// it. Curvature is 0: by itself such a cloud is one moment (a simulated,
// rendered scan), and nothing is motion-compensated.
//
// With time_field, each kept point's absolute time, seconds, is read from that
// float64 field into `times` (and `dense_times`) -- for a cloud that carries it
// (the Lynx M20's `timestamp`), which ScanMerger then cuts into scans by. A
// point whose time is not finite is skipped. A cloud with no such float64
// field leaves them empty and the caller decides.
//
// With source_field, each kept point of the filter's cloud also gets that
// integer field's value in `sources` -- which lidar of a merged cloud it came
// from (the M20's `ring`: 0-95 front, 96-191 rear), for ScanMerger to wait for
// the late one. Empty when the cloud has no such integer field.
ConvertedCloud pc2ToPCL(
  const sensor_msgs::msg::PointCloud2 & msg, const DecimateOptions & options,
  const std::string & time_field = "", const std::string & source_field = "");

double getSec(const std_msgs::msg::Header & header);
builtin_interfaces::msg::Time getTime(double sec);

}  // namespace syncai_pointlio
