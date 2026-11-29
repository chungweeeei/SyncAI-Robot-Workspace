// The two converters that turn a lidar message into the clouds the node
// buffers (utils.h), on messages built here: no ROS graph, only the message
// types. What a change to them must not move:
//  - the filter's cloud is exactly the raw points whose index is a multiple of
//    lidar_filter_num, whatever dense_filter_num is -- which points the filter
//    sees is the estimator's input, and a replay only matches if it holds;
//  - the dense cloud is taken from the same message by its own stride, and
//    holds the filter's points when that stride divides the filter's;
//  - a point out of range, not finite, or (Livox) of a bad line / tag is
//    dropped, and a message with nothing left is an empty cloud, never a null
//    one -- the node tells such a message from a scan by that;
//  - per-point time and the source field come back index for index with the
//    cloud when the message has them, and empty when it does not.
// Both converters share one decimation rule now; until 2026-11-29 each had its
// own, and a lidar_filter_num of 0 was read as 1 by one and divided by in the
// other.

#include <gtest/gtest.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <vector>

#include "syncai_pointlio/utils.h"

using syncai_pointlio::ConvertedCloud;
using syncai_pointlio::DecimateOptions;
using syncai_pointlio::livox2PCL;
using syncai_pointlio::pc2ToPCL;

namespace
{

// The raw index of every point of `cloud`: each test point carries its own in
// `intensity` (PointCloud2) or `reflectivity` (Livox).
std::vector<int> rawIndices(const CloudType & cloud)
{
  std::vector<int> out;
  for (const auto & p : cloud) out.push_back(static_cast<int>(std::lround(p.intensity)));
  return out;
}

std::vector<int> multiplesOf(int stride, int n)
{
  std::vector<int> out;
  for (int i = 0; i < n; i += stride) out.push_back(i);
  return out;
}

// A cloud in the shape of the Lynx M20's: x / y / z / intensity float32, a
// float64 `timestamp` of absolute seconds, a uint16 `ring`. Padded to 32 bytes
// a point so that every float64 is aligned. Point i sits 1 m out on x, its
// index in `intensity`, at time 100 + i ms, on ring i.
sensor_msgs::msg::PointCloud2 m20Cloud(int n)
{
  sensor_msgs::msg::PointCloud2 msg;
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(
    7, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
    sensor_msgs::msg::PointField::FLOAT32, "timestamp", 1, sensor_msgs::msg::PointField::FLOAT64,
    "ring", 1, sensor_msgs::msg::PointField::UINT16, "pad", 3,
    sensor_msgs::msg::PointField::UINT16);
  modifier.resize(n);
  msg.height = 1;
  msg.width = n;
  msg.row_step = msg.point_step * n;
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z"),
    intensity(msg, "intensity");
  sensor_msgs::PointCloud2Iterator<double> time(msg, "timestamp");
  sensor_msgs::PointCloud2Iterator<uint16_t> ring(msg, "ring");
  for (int i = 0; i < n; ++i, ++x, ++y, ++z, ++intensity, ++time, ++ring) {
    *x = 1.0f;
    *y = 0.0f;
    *z = 0.0f;
    *intensity = static_cast<float>(i);
    *time = 100.0 + 0.001 * i;
    *ring = static_cast<uint16_t>(i);
  }
  return msg;
}

void setX(sensor_msgs::msg::PointCloud2 & msg, int i, float value)
{
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x");
  x += i;
  *x = value;
}

void setTime(sensor_msgs::msg::PointCloud2 & msg, int i, double value)
{
  sensor_msgs::PointCloud2Iterator<double> time(msg, "timestamp");
  time += i;
  *time = value;
}

// A Livox scan: point i 1 m out on x, its index in `reflectivity`, i ms into
// the scan, on line 0 with a good-return tag.
livox_ros_driver2::msg::CustomMsg livoxScan(int n)
{
  livox_ros_driver2::msg::CustomMsg msg;
  msg.point_num = n;
  msg.points.resize(n);
  for (int i = 0; i < n; ++i) {
    auto & p = msg.points[i];
    p.x = 1.0f;
    p.y = 0.0f;
    p.z = 0.0f;
    p.reflectivity = static_cast<uint8_t>(i);
    p.offset_time = static_cast<uint32_t>(i) * 1000000u;
    p.line = 0;
    p.tag = 0x10;
  }
  return msg;
}

DecimateOptions options(int filter_num, int dense_filter_num = 0)
{
  DecimateOptions o;
  o.filter_num = filter_num;
  o.dense_filter_num = dense_filter_num;
  o.min_range = 0.5;
  o.max_range = 20.0;
  return o;
}

bool isSubset(const std::vector<int> & part, const std::vector<int> & whole)
{
  const std::set<int> all(whole.begin(), whole.end());
  for (const int v : part) {
    if (!all.count(v)) return false;
  }
  return true;
}

}  // namespace

TEST(CloudConvert, FilterKeepsTheMultiplesOfItsStride)
{
  const int n = 40;
  const ConvertedCloud pc2 = pc2ToPCL(m20Cloud(n), options(5));
  EXPECT_EQ(rawIndices(*pc2.cloud), multiplesOf(5, n));
  // No dense cloud of its own: the filter's, the same object
  EXPECT_EQ(pc2.dense, pc2.cloud);

  const ConvertedCloud livox = livox2PCL(livoxScan(n), options(5));
  EXPECT_EQ(rawIndices(*livox.cloud), multiplesOf(5, n));
  EXPECT_EQ(livox.dense, livox.cloud);
}

// The G23's 6 / 2 and the M20's 5 / 1: the stride of the dense cloud divides
// the filter's, so body_cloud's points are all in body_cloud_dense.
TEST(CloudConvert, DenseIsASupersetWhenItsStrideDivides)
{
  const int n = 60;
  for (const auto & [filter, dense] : {std::pair<int, int>{6, 2}, std::pair<int, int>{5, 1}}) {
    const ConvertedCloud pc2 = pc2ToPCL(m20Cloud(n), options(filter, dense));
    EXPECT_EQ(rawIndices(*pc2.cloud), multiplesOf(filter, n));
    EXPECT_EQ(rawIndices(*pc2.dense), multiplesOf(dense, n));
    EXPECT_TRUE(isSubset(rawIndices(*pc2.cloud), rawIndices(*pc2.dense)));

    const ConvertedCloud livox = livox2PCL(livoxScan(n), options(filter, dense));
    EXPECT_EQ(rawIndices(*livox.cloud), multiplesOf(filter, n));
    EXPECT_EQ(rawIndices(*livox.dense), multiplesOf(dense, n));
  }
}

// A dense stride that does not divide the filter's (the node warns): each
// cloud still keeps its own multiples, and the filter's are what they are
// without a dense cloud. The Livox converter steps by their gcd.
TEST(CloudConvert, FilterDoesNotChangeWithTheDenseStride)
{
  const int n = 60;
  const std::vector<int> alone = rawIndices(*livox2PCL(livoxScan(n), options(6)).cloud);
  for (const int dense : {4, 5}) {
    const ConvertedCloud livox = livox2PCL(livoxScan(n), options(6, dense));
    EXPECT_EQ(rawIndices(*livox.cloud), alone) << "dense " << dense;
    EXPECT_EQ(rawIndices(*livox.dense), multiplesOf(dense, n)) << "dense " << dense;
    const ConvertedCloud pc2 = pc2ToPCL(m20Cloud(n), options(6, dense));
    EXPECT_EQ(rawIndices(*pc2.cloud), alone) << "dense " << dense;
    EXPECT_EQ(rawIndices(*pc2.dense), multiplesOf(dense, n)) << "dense " << dense;
  }
}

// A dense stride of 0, or of the filter's or more, is no dense cloud.
TEST(CloudConvert, ADenseStrideThatIsNotFinerIsOff)
{
  for (const int dense : {0, -1, 6, 7}) {
    const ConvertedCloud pc2 = pc2ToPCL(m20Cloud(30), options(6, dense));
    EXPECT_EQ(pc2.dense, pc2.cloud) << "dense " << dense;
    const ConvertedCloud livox = livox2PCL(livoxScan(30), options(6, dense));
    EXPECT_EQ(livox.dense, livox.cloud) << "dense " << dense;
  }
}

// lidar_filter_num 0 or below is every point, in both: the Livox converter
// divided by it until 2026-11-29.
TEST(CloudConvert, AFilterStrideUnderOneIsOne)
{
  const int n = 12;
  for (const int filter : {0, -3}) {
    EXPECT_EQ(rawIndices(*pc2ToPCL(m20Cloud(n), options(filter)).cloud), multiplesOf(1, n));
    EXPECT_EQ(rawIndices(*livox2PCL(livoxScan(n), options(filter)).cloud), multiplesOf(1, n));
  }
}

TEST(CloudConvert, OutOfRangeAndNonFinitePointsAreDropped)
{
  sensor_msgs::msg::PointCloud2 msg = m20Cloud(6);
  setX(msg, 1, 0.2f);   // nearer than min_range
  setX(msg, 2, 50.0f);  // farther than max_range
  setX(msg, 3, std::numeric_limits<float>::quiet_NaN());
  setX(msg, 4, 0.5f);   // on min_range: kept
  setX(msg, 5, 20.0f);  // on max_range: kept
  EXPECT_EQ(rawIndices(*pc2ToPCL(msg, options(1)).cloud), (std::vector<int>{0, 4, 5}));

  livox_ros_driver2::msg::CustomMsg scan = livoxScan(7);
  scan.points[1].x = 0.2f;
  scan.points[2].x = 50.0f;
  scan.points[3].line = 4;    // not one of lines 0-3
  scan.points[4].tag = 0x20;  // not a good return
  scan.points[5].tag = 0x00;  // a good return
  EXPECT_EQ(rawIndices(*livox2PCL(scan, options(1)).cloud), (std::vector<int>{0, 5, 6}));
}

// Everything out of range: an empty cloud and an empty dense one, neither
// null. The node drops such a message; a scan with no point has no end time.
TEST(CloudConvert, AMessageWithNothingKeptIsAnEmptyCloud)
{
  DecimateOptions far = options(2, 1);
  far.min_range = 5.0;
  const ConvertedCloud pc2 = pc2ToPCL(m20Cloud(10), far, "timestamp", "ring");
  ASSERT_TRUE(pc2.cloud);
  ASSERT_TRUE(pc2.dense);
  EXPECT_TRUE(pc2.cloud->empty());
  EXPECT_TRUE(pc2.dense->empty());
  EXPECT_TRUE(pc2.times.empty());
  EXPECT_TRUE(pc2.sources.empty());

  const ConvertedCloud livox = livox2PCL(livoxScan(10), far);
  ASSERT_TRUE(livox.cloud);
  ASSERT_TRUE(livox.dense);
  EXPECT_TRUE(livox.cloud->empty());
  EXPECT_TRUE(livox.dense->empty());

  // And a message with no point at all
  EXPECT_TRUE(pc2ToPCL(m20Cloud(0), options(1)).cloud->empty());
  EXPECT_TRUE(livox2PCL(livoxScan(0), options(1)).cloud->empty());
}

// A Livox point's curvature is its own offset into the scan, in ms.
TEST(CloudConvert, LivoxCurvatureIsTheOffsetInMilliseconds)
{
  const ConvertedCloud livox = livox2PCL(livoxScan(20), options(4));
  ASSERT_EQ(livox.cloud->size(), 5u);
  for (const auto & p : *livox.cloud) EXPECT_FLOAT_EQ(p.curvature, p.intensity);
}

// The M20's shape: every kept point's time and ring, index for index, for the
// filter's cloud; the times for the dense one too.
TEST(CloudConvert, TimeAndSourceComeBackIndexForIndex)
{
  const int n = 30;
  const ConvertedCloud in = pc2ToPCL(m20Cloud(n), options(5, 1), "timestamp", "ring");
  ASSERT_EQ(in.times.size(), in.cloud->size());
  ASSERT_EQ(in.sources.size(), in.cloud->size());
  ASSERT_EQ(in.dense_times.size(), in.dense->size());
  for (std::size_t k = 0; k < in.cloud->size(); ++k) {
    const int raw = static_cast<int>(std::lround(in.cloud->points[k].intensity));
    EXPECT_DOUBLE_EQ(in.times[k], 100.0 + 0.001 * raw);
    EXPECT_EQ(in.sources[k], raw);
    // Left for the scan merger to fill from the times
    EXPECT_EQ(in.cloud->points[k].curvature, 0.0f);
  }
  for (std::size_t k = 0; k < in.dense->size(); ++k) {
    const int raw = static_cast<int>(std::lround(in.dense->points[k].intensity));
    EXPECT_DOUBLE_EQ(in.dense_times[k], 100.0 + 0.001 * raw);
  }
}

// A point whose time is not finite cannot be placed in any scan: skipped, and
// the raw index of the points after it does not move.
TEST(CloudConvert, APointWithNoFiniteTimeIsSkipped)
{
  sensor_msgs::msg::PointCloud2 msg = m20Cloud(12);
  setTime(msg, 4, std::numeric_limits<double>::quiet_NaN());
  const ConvertedCloud in = pc2ToPCL(msg, options(2), "timestamp");
  EXPECT_EQ(rawIndices(*in.cloud), (std::vector<int>{0, 2, 6, 8, 10}));
  EXPECT_EQ(in.times.size(), in.cloud->size());
  // Without the time field asked for, the same point is kept
  EXPECT_EQ(rawIndices(*pc2ToPCL(msg, options(2)).cloud), multiplesOf(2, 12));
}

// Not asked for, not in the cloud, or of the wrong type: empty, and the cloud
// itself is what it would be without. The node says so once and goes on.
TEST(CloudConvert, AFieldTheCloudLacksLeavesItsVectorEmpty)
{
  const sensor_msgs::msg::PointCloud2 msg = m20Cloud(10);
  const ConvertedCloud none = pc2ToPCL(msg, options(2));
  EXPECT_TRUE(none.times.empty());
  EXPECT_TRUE(none.dense_times.empty());
  EXPECT_TRUE(none.sources.empty());

  const ConvertedCloud missing = pc2ToPCL(msg, options(2), "t", "lidar_id");
  EXPECT_TRUE(missing.times.empty());
  EXPECT_TRUE(missing.sources.empty());
  EXPECT_EQ(rawIndices(*missing.cloud), multiplesOf(2, 10));

  // `intensity` is a float32: neither a float64 time nor an integer source.
  // `pad` is an integer field of three values: not one value a point.
  const ConvertedCloud wrong_type = pc2ToPCL(msg, options(2), "intensity", "intensity");
  EXPECT_TRUE(wrong_type.times.empty());
  EXPECT_TRUE(wrong_type.sources.empty());
  EXPECT_TRUE(pc2ToPCL(msg, options(2), "", "pad").sources.empty());
}

// A cloud of x / y / z alone (a simulated scan): intensity 0, nothing else
// asked of it.
TEST(CloudConvert, IntensityIsOptional)
{
  sensor_msgs::msg::PointCloud2 msg;
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(4);
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  for (int i = 0; i < 4; ++i, ++x, ++y, ++z) {
    *x = 1.0f + i;
    *y = 0.0f;
    *z = 0.0f;
  }
  const ConvertedCloud in = pc2ToPCL(msg, options(1));
  ASSERT_EQ(in.cloud->size(), 4u);
  for (const auto & p : *in.cloud) EXPECT_EQ(p.intensity, 0.0f);
  EXPECT_FLOAT_EQ(in.cloud->points[3].x, 4.0f);
}

TEST(CloudConvert, StampRoundTrip)
{
  std_msgs::msg::Header header;
  header.stamp.sec = 1732500000;
  header.stamp.nanosec = 250000000u;
  const double sec = syncai_pointlio::getSec(header);
  EXPECT_DOUBLE_EQ(sec, 1732500000.25);
  const auto stamp = syncai_pointlio::getTime(sec);
  EXPECT_EQ(stamp.sec, 1732500000);
  EXPECT_NEAR(static_cast<double>(stamp.nanosec), 250000000.0, 1000.0);
}
