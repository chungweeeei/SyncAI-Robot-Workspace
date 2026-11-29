#include "syncai_pointlio/utils.h"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <numeric>

namespace syncai_pointlio
{

namespace
{

// What both converters ask of a raw point index and of a point's range. One
// copy: the two used to carry their own, and had drifted -- only the
// PointCloud2 one read a filter_num under 1 as 1 (the Livox one divided by
// it), only the Livox one stepped over the indices neither cloud wants.
class Decimator
{
public:
  explicit Decimator(const DecimateOptions & options)
  : m_filter_num(std::max(options.filter_num, 1)),
    m_dense_filter_num(options.dense_filter_num),
    m_has_dense(options.dense_filter_num > 0 && options.dense_filter_num < m_filter_num),
    m_min_sq(options.min_range * options.min_range),
    m_max_sq(options.max_range * options.max_range)
  {
  }

  int filterNum() const { return m_filter_num; }
  int denseFilterNum() const { return m_dense_filter_num; }
  // Whether the dense cloud is one of its own, not the filter's
  bool hasDense() const { return m_has_dense; }

  // The filter's cloud keeps exactly the indices it kept before the dense
  // output existed (i % filter_num == 0), so what the filter sees does not
  // change with dense_filter_num.
  bool keep(std::size_t i) const { return i % m_filter_num == 0; }
  bool keepDense(std::size_t i) const { return m_has_dense && i % m_dense_filter_num == 0; }
  // The largest stride that still visits every index either cloud wants
  int step() const
  {
    return m_has_dense ? std::gcd(m_filter_num, m_dense_filter_num) : m_filter_num;
  }

  // Of a squared range, m^2. Each converter squares its own coordinates (the
  // Livox one in float, the PointCloud2 one in double, as each always has), so
  // a point on a bound is judged as it was.
  bool inRange(double range_sq) const { return !(range_sq < m_min_sq) && !(range_sq > m_max_sq); }

private:
  int m_filter_num;
  int m_dense_filter_num;
  bool m_has_dense;
  double m_min_sq;
  double m_max_sq;
};

ConvertedCloud makeClouds(const Decimator & pick, std::size_t point_num)
{
  ConvertedCloud out;
  out.cloud.reset(new CloudType);
  out.cloud->reserve(point_num / pick.filterNum() + 1);
  if (pick.hasDense()) {
    out.dense.reset(new CloudType);
    out.dense->reserve(point_num / pick.denseFilterNum() + 1);
  } else {
    out.dense = out.cloud;
  }
  return out;
}

const sensor_msgs::msg::PointField * findField(
  const sensor_msgs::msg::PointCloud2 & msg, const std::string & name)
{
  if (name.empty()) return nullptr;
  for (const auto & f : msg.fields) {
    if (f.name == name) return &f;
  }
  return nullptr;
}

// Point i's value of an integer field, whatever its width: read by offset,
// since the type is the sensor's choice (the M20's `ring` is uint16).
long readInteger(
  const sensor_msgs::msg::PointCloud2 & msg, const sensor_msgs::msg::PointField & field,
  std::size_t i)
{
  const std::size_t width = msg.width > 0 ? msg.width : 1;
  const uint8_t * ptr =
    msg.data.data() + (i / width) * msg.row_step + (i % width) * msg.point_step + field.offset;
  switch (field.datatype) {
    case sensor_msgs::msg::PointField::INT8: {
      int8_t v;
      std::memcpy(&v, ptr, 1);
      return v;
    }
    case sensor_msgs::msg::PointField::UINT8: {
      uint8_t v;
      std::memcpy(&v, ptr, 1);
      return v;
    }
    case sensor_msgs::msg::PointField::INT16: {
      int16_t v;
      std::memcpy(&v, ptr, 2);
      return v;
    }
    case sensor_msgs::msg::PointField::UINT16: {
      uint16_t v;
      std::memcpy(&v, ptr, 2);
      return v;
    }
    case sensor_msgs::msg::PointField::INT32: {
      int32_t v;
      std::memcpy(&v, ptr, 4);
      return v;
    }
    default: {
      uint32_t v;
      std::memcpy(&v, ptr, 4);
      return static_cast<long>(v);
    }
  }
}

}  // namespace

ConvertedCloud pc2ToPCL(
  const sensor_msgs::msg::PointCloud2 & msg, const DecimateOptions & options,
  const std::string & time_field, const std::string & source_field)
{
  const Decimator pick(options);
  const std::size_t point_num =
    static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  ConvertedCloud out = makeClouds(pick, point_num);

  sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "z");

  // intensity is optional (a simulated cloud often carries x/y/z only)
  std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> it_i;
  if (findField(msg, "intensity")) {
    it_i.reset(new sensor_msgs::PointCloud2ConstIterator<float>(msg, "intensity"));
  }

  // Per-point absolute time, when the caller names the field and the cloud has
  // it as one float64 (the M20's `timestamp`). Any other layout reads as "no
  // time": the times stay empty.
  const sensor_msgs::msg::PointField * time_f = findField(msg, time_field);
  if (time_f && (time_f->datatype != sensor_msgs::msg::PointField::FLOAT64 || time_f->count != 1)) {
    time_f = nullptr;
  }
  std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<double>> it_t;
  if (time_f) it_t.reset(new sensor_msgs::PointCloud2ConstIterator<double>(msg, time_field));

  // Which lidar a point came from, when the caller names an integer field for
  // it. Any other layout reads as "no source": the sources stay empty.
  const sensor_msgs::msg::PointField * source_f = findField(msg, source_field);
  if (
    source_f &&
    (source_f->count != 1 || source_f->datatype == sensor_msgs::msg::PointField::FLOAT32 ||
     source_f->datatype == sensor_msgs::msg::PointField::FLOAT64)) {
    source_f = nullptr;
  }

  std::size_t idx = 0;
  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++idx) {
    float intensity = 0.0f;
    if (it_i) {
      intensity = *(*it_i);
      ++(*it_i);
    }
    double time = 0.0;
    if (it_t) {
      time = *(*it_t);
      ++(*it_t);
      if (!std::isfinite(time)) continue;
    }
    const bool keep = pick.keep(idx);
    const bool keep_dense = pick.keepDense(idx);
    if (!keep && !keep_dense) continue;
    const float x = *it_x, y = *it_y, z = *it_z;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    const double range_sq =
      static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z;
    if (!pick.inRange(range_sq)) continue;
    PointType p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = intensity;
    // No per-point time here: a snapshot, no deskew (ScanMerger sets it from
    // the times)
    p.curvature = 0.0f;
    if (keep) {
      out.cloud->push_back(p);
      if (it_t) out.times.push_back(time);
      if (source_f) out.sources.push_back(readInteger(msg, *source_f, idx));
    }
    if (keep_dense) {
      out.dense->push_back(p);
      if (it_t) out.dense_times.push_back(time);
    }
  }
  return out;
}

ConvertedCloud livox2PCL(
  const livox_ros_driver2::msg::CustomMsg & msg, const DecimateOptions & options)
{
  const Decimator pick(options);
  const std::size_t point_num = std::min<std::size_t>(msg.point_num, msg.points.size());
  ConvertedCloud out = makeClouds(pick, point_num);

  // One pass for both clouds, stepping over the indices neither wants
  const std::size_t step = static_cast<std::size_t>(pick.step());
  for (std::size_t i = 0; i < point_num; i += step) {
    const bool keep = pick.keep(i);
    const bool keep_dense = pick.keepDense(i);
    if (!keep && !keep_dense) continue;
    const auto & raw = msg.points[i];
    if (raw.line >= 4 || ((raw.tag & 0x30) != 0x10 && (raw.tag & 0x30) != 0x00)) continue;
    const float x = raw.x;
    const float y = raw.y;
    const float z = raw.z;
    if (!pick.inRange(x * x + y * y + z * z)) continue;
    PointType p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = raw.reflectivity;
    p.curvature = raw.offset_time / 1000000.0f;
    if (keep) out.cloud->push_back(p);
    if (keep_dense) out.dense->push_back(p);
  }
  return out;
}

double getSec(const std_msgs::msg::Header & header)
{
  return static_cast<double>(header.stamp.sec) + static_cast<double>(header.stamp.nanosec) * 1e-9;
}

builtin_interfaces::msg::Time getTime(double sec)
{
  builtin_interfaces::msg::Time time_msg;
  time_msg.sec = static_cast<int32_t>(sec);
  time_msg.nanosec = static_cast<uint32_t>((sec - time_msg.sec) * 1e9);
  return time_msg;
}

}  // namespace syncai_pointlio
