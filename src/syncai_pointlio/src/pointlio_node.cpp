#include "syncai_pointlio/pointlio_node.hpp"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>

using namespace std::chrono_literals;

namespace syncai_pointlio
{

namespace
{
// See imuCB.
constexpr double kImuGapWarnSec = 0.030;
// See reportBacklog: one line per window, not one per skipped scan.
constexpr double kBacklogReportSec = 5.0;
// See requireSensorKeys: the parameters with no default.
constexpr const char * kSensorKeys[] = {
  "lidar_type", "imu_acc_scale", "lidar_min_range", "satu_gyro", "satu_acc", "r_il", "t_il"};
// See validateConfig: how far r_il's R^T R may be from the identity.
constexpr double kRotationTolerance = 1e-4;

// "x, y, z, intensity": what a cloud does carry, for the errors that say a
// field named in the params is not in it.
std::string fieldNames(const sensor_msgs::msg::PointCloud2 & msg)
{
  std::string names;
  for (const auto & f : msg.fields) names += (names.empty() ? "" : ", ") + f.name;
  return names;
}
}  // namespace

PointLIONode::PointLIONode() : Node("pointlio_node")
{
  RCLCPP_INFO(this->get_logger(), "[PointLIONode][%s] Point-LIO Node Started", __func__);
  loadParameters();

  // The sensor callbacks get a callback group of their own, and main() runs
  // a two-thread MultiThreadedExecutor, so ingest never waits for timerCB.
  // Until 2026-10 everything shared the default group under a single-threaded
  // spin(): imuCB could not run while timerCB was busy, the IMU reader held
  // 10 samples (50 ms at 200 Hz), and any timerCB longer than that (an
  // ikd-tree rebuild, the two deskews, a big toROSMsg) let the reader history
  // overwrite its oldest samples -- silently; RELIABLE does not help, the drop
  // is the reader's own. The filter then predicted across the hole with no
  // measurement and drifted with no error anywhere. Suspected replaying
  // dp1f_1012, whose bag itself is gap-free (200 Hz, no hole past 23 ms).
  //
  // MutuallyExclusive, not Reentrant: with two threads, a reentrant sensor
  // group could take both and leave the timer waiting -- the inverse of the
  // bug. timerCB and resetCB stay in the default group, so they still exclude
  // each other; see resetCB for why that is load-bearing.
  m_sensor_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sensor_options;
  sensor_options.callback_group = m_sensor_group;

  // register imu subscriber. Depth 2000 (~10 s at the MID360's 200 Hz) is the
  // backstop now, not the fix: the sensor group has its own thread, but
  // lidarCB's conversion runs in the same group, and a starved reader should
  // cost latency rather than samples. Upstream Point-LIO uses 200000.
  m_imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
    m_node_config.imu_topic, rclcpp::QoS(rclcpp::KeepLast(2000)),
    std::bind(&PointLIONode::imuCB, this, std::placeholders::_1), sensor_options);

  // register scan subscriber. Log the resolved name so a missing/incorrect
  // remapping is visible at startup instead of showing up as "no data". Depth
  // 100 (10 s at 10 Hz) for the same reason as the IMU's; 10 was a full second
  // there, so it never bit, but a stalled reader should cost lag, not scans.
  //
  // Best effort, for every lidar (2026-11-24). A reliable reader never matches
  // a best-effort writer and receives nothing, with no error anywhere -- the
  // M20's /LIDAR/POINTS_UDP is best effort -- while a best-effort reader
  // matches either kind. Against the G23's reliable Livox writer it means a
  // fragment lost on a busy host loses that scan instead of being resent:
  // the filter predicts through it on the IMU (the backlog guard skips scans
  // on purpose the same way), and the health log's scans-per-second shows how
  // many. The IMU reader stays reliable: both robots' IMU writers are, and an
  // IMU hole is a prediction with no measurement (see the depth above).
  const auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(100)).best_effort();
  if (m_node_config.lidar_type == 1) {
    m_pc2_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      m_node_config.lidar_topic, lidar_qos,
      std::bind(&PointLIONode::pc2CB, this, std::placeholders::_1), sensor_options);
    RCLCPP_INFO(
      this->get_logger(), "[PointLIONode][%s] Lidar input: sensor_msgs/PointCloud2 (%s)", __func__,
      m_pc2_sub->get_topic_name());
    if (!m_node_config.lidar_time_field.empty()) {
      // The one rule the merger cannot check itself: it never sees the field's
      // name, only the bounds, and with none it would run on the fixed
      // holdback alone and say nothing.
      if (!m_node_config.lidar_source_field.empty() && m_node_config.merger.source_bounds.empty()) {
        throw std::invalid_argument(
          "lidar_source_field '" + m_node_config.lidar_source_field +
          "' is set but lidar_source_bounds is empty: give each lidar's range of that field's "
          "values as [b0, b1, ...], or leave the field empty for one fixed holdback");
      }
      try {
        m_scan_merger = std::make_unique<ScanMerger>(m_node_config.merger);
      } catch (const std::invalid_argument & e) {
        // The merger names its own fields; say which parameter each one is.
        throw std::invalid_argument(
          std::string(e.what()) +
          " -- its parameters: holdback = lidar_merge_holdback, scan_period = lidar_scan_period, "
          "end_tolerance = lidar_merge_end_tolerance, source_bounds = lidar_source_bounds, "
          "source_timeout = lidar_source_timeout");
      }
      if (m_scan_merger->numSources() > 0) {
        std::string ranges;
        for (std::size_t i = 0; i < m_scan_merger->numSources(); ++i) {
          ranges += (i ? ", " : "") + sourceName(i);
        }
        RCLCPP_INFO(
          this->get_logger(),
          "[PointLIONode][%s] Per-point time from the cloud's '%s' field: scans of %.0f ms cut by "
          "time, handed to the filter once every lidar has passed their end (%s; %.1f ms short "
          "of it counts), at most %.0f ms behind the newest point; a lidar %.1f s behind the "
          "others is not waited for",
          __func__, m_node_config.lidar_time_field.c_str(), m_node_config.merger.scan_period * 1e3,
          ranges.c_str(), m_node_config.merger.end_tolerance * 1e3,
          m_node_config.merger.holdback * 1e3, m_node_config.merger.source_timeout);
      } else {
        RCLCPP_INFO(
          this->get_logger(),
          "[PointLIONode][%s] Per-point time from the cloud's '%s' field: scans of %.0f ms cut by "
          "time, handed to the filter once %.0f ms behind the newest point (%.1f ms short of it "
          "counts)",
          __func__, m_node_config.lidar_time_field.c_str(), m_node_config.merger.scan_period * 1e3,
          m_node_config.merger.holdback * 1e3, m_node_config.merger.end_tolerance * 1e3);
      }
    }
  } else {
    m_lidar_sub = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
      m_node_config.lidar_topic, lidar_qos,
      std::bind(&PointLIONode::lidarCB, this, std::placeholders::_1), sensor_options);
    RCLCPP_INFO(
      this->get_logger(), "[PointLIONode][%s] Lidar input: livox_ros_driver2/CustomMsg (%s)",
      __func__, m_lidar_sub->get_topic_name());
  }
  RCLCPP_INFO(
    this->get_logger(), "[PointLIONode][%s] IMU input: %s", __func__, m_imu_sub->get_topic_name());

  // register publisher
  m_body_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", 10000);
  m_world_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud", 10000);
  // Depth 10, not the 10000 the others carry: ~130 KB a message, and a slow
  // subscriber should lose old scans rather than queue minutes of them.
  m_body_cloud_dense_pub =
    this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud_dense", 10);
  m_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("lio_odom", 10000);

  // register transform broadcaster
  m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

  // initialize EKF & Map builder
  m_kf = std::make_shared<PointEKF>();
  m_builder = std::make_shared<MapBuilder>(m_builder_config, m_kf);

  // register timer
  m_timer = this->create_wall_timer(20ms, std::bind(&PointLIONode::timerCB, this));

  // The node's only service, and its first: throw the solution away and start
  // over. Relative name, so it lands on /<robot_id>/pointlio/reset -- the
  // workspace rule, and what lets pgo_node reach it through a config key
  // instead of spelling a namespace it does not own. The type lives in
  // syncai_common because the client (pgo_node, syncai_mapping) and this server
  // are two packages, and the backend that drives the whole reset builds
  // against that interface package.
  m_reset_srv = this->create_service<syncai_common::srv::ResetLIO>(
    "reset", std::bind(&PointLIONode::resetCB, this, std::placeholders::_1, std::placeholders::_2));
}

// Everything is a declared ROS parameter, fed by params/pointlio_params.yaml
// through the launch file's `parameters=[...]`. The node used to take a single
// `config_path` parameter and parse that YAML itself with yaml-cpp, which put
// it outside every ROS tool: `ros2 param list/get/dump` showed only
// config_path, a launch-level override could not touch a single value, and
// the launch file had to rewrite the whole YAML into a /tmp file just to
// inject the robot_id prefix. Declaring them properly is what lets the launch
// layer the two robot_id-dependent frame names on top of the shared file.
//
// Three rules, the same for every parameter (2026-11-29):
//  - Read once, here, and read-only from then on (declare()). Nothing in the
//    node re-reads a parameter, so a `ros2 param set` used to answer
//    "successful" and change nothing; now it is refused.
//  - The defaults repeat the struct defaults (NodeConfig here, Config in
//    map_builder/commons.h), so a key missing from the params file is the
//    value a node run without one has -- EXCEPT the robot's sensors
//    (kSensorKeys), which have no default to fall back to: see
//    requireSensorKeys().
//  - A value the node cannot run on stops it (validateConfig()), with the
//    parameter's name, the value and what is allowed. Until then some were
//    refused, some replaced by a fallback after an ERROR, and some not
//    looked at -- a lidar_filter_num of 0 divided by zero in the Livox
//    converter, a batch_max_points of 0 never left processGroup's loop.
void PointLIONode::loadParameters()
{
  requireSensorKeys();

  // Frame names. TF frame ids are NOT namespaced by ROS, so the launch file
  // overrides both with the <robot_id>/ prefix; these are only the fallbacks
  // for running pointlio_node bare.
  m_node_config.body_frame = declare("body_frame", m_node_config.body_frame);
  m_node_config.world_frame = declare("world_frame", m_node_config.world_frame);
  m_node_config.print_time_cost = declare("print_time_cost", m_node_config.print_time_cost);
  m_node_config.lidar_type = declare("lidar_type", m_node_config.lidar_type);
  // Input topics; NodeConfig has why they are parameters
  m_node_config.lidar_topic = declare("lidar_topic", m_node_config.lidar_topic);
  m_node_config.imu_topic = declare("imu_topic", m_node_config.imu_topic);
  // Per-point time of a PointCloud2 lidar and the scan merger; NodeConfig has the argument
  m_node_config.lidar_time_field = declare("lidar_time_field", m_node_config.lidar_time_field);
  m_node_config.merger.holdback = declare("lidar_merge_holdback", m_node_config.merger.holdback);
  m_node_config.merger.scan_period = declare("lidar_scan_period", m_node_config.merger.scan_period);
  m_node_config.merger.end_tolerance =
    declare("lidar_merge_end_tolerance", m_node_config.merger.end_tolerance);
  m_node_config.lidar_source_field =
    declare("lidar_source_field", m_node_config.lidar_source_field);
  // Handed to the merger only with a field to read them by: the params file
  // cannot write an empty list (it has no type), so its [0] is a placeholder.
  const std::vector<int64_t> source_bounds = declare("lidar_source_bounds", std::vector<int64_t>{});
  if (!m_node_config.lidar_source_field.empty()) {
    m_node_config.merger.source_bounds.assign(source_bounds.begin(), source_bounds.end());
  }
  m_node_config.merger.source_timeout =
    declare("lidar_source_timeout", m_node_config.merger.source_timeout);
  m_node_config.imu_acc_scale = declare("imu_acc_scale", m_node_config.imu_acc_scale);
  // The backlog guard; NodeConfig has the argument.
  m_node_config.max_lidar_backlog = declare("max_lidar_backlog", m_node_config.max_lidar_backlog);
  m_node_config.max_lidar_skip = declare("max_lidar_skip", m_node_config.max_lidar_skip);
  // The health log; NodeConfig has what each one decides.
  m_node_config.health_summary_period =
    declare("health.summary_period", m_node_config.health_summary_period);
  m_node_config.health_max_speed = declare("health.max_speed", m_node_config.health_max_speed);
  m_node_config.health_min_effective_ratio =
    declare("health.min_effective_ratio", m_node_config.health_min_effective_ratio);

  // config for map builder
  m_builder_config.lidar_filter_num =
    declare("lidar_filter_num", m_builder_config.lidar_filter_num);
  m_node_config.dense_filter_num = declare("dense_filter_num", m_node_config.dense_filter_num);
  m_builder_config.lidar_min_range = declare("lidar_min_range", m_builder_config.lidar_min_range);
  m_builder_config.lidar_max_range = declare("lidar_max_range", m_builder_config.lidar_max_range);
  m_builder_config.scan_resolution = declare("scan_resolution", m_builder_config.scan_resolution);
  m_builder_config.map_resolution = declare("map_resolution", m_builder_config.map_resolution);
  // The local map (IVoxMap)
  m_builder_config.map_grid_resolution =
    declare("map_grid_resolution", m_builder_config.map_grid_resolution);
  m_builder_config.map_capacity = declare("map_capacity", m_builder_config.map_capacity);
  m_builder_config.map_nearby = declare("map_nearby", m_builder_config.map_nearby);

  // Point-LIO output model
  m_builder_config.gyr_cov_output = declare("gyr_cov_output", m_builder_config.gyr_cov_output);
  m_builder_config.acc_cov_output = declare("acc_cov_output", m_builder_config.acc_cov_output);
  m_builder_config.b_gyr_cov = declare("b_gyr_cov", m_builder_config.b_gyr_cov);
  m_builder_config.b_acc_cov = declare("b_acc_cov", m_builder_config.b_acc_cov);
  m_builder_config.imu_meas_omg_cov =
    declare("imu_meas_omg_cov", m_builder_config.imu_meas_omg_cov);
  m_builder_config.imu_meas_acc_cov =
    declare("imu_meas_acc_cov", m_builder_config.imu_meas_acc_cov);
  m_builder_config.satu_gyro = declare("satu_gyro", m_builder_config.satu_gyro);
  m_builder_config.satu_acc = declare("satu_acc", m_builder_config.satu_acc);
  m_builder_config.lidar_meas_cov = declare("lidar_meas_cov", m_builder_config.lidar_meas_cov);
  m_builder_config.plane_thr = declare("plane_thr", m_builder_config.plane_thr);
  m_builder_config.batch_max_points =
    declare("batch_max_points", m_builder_config.batch_max_points);

  m_builder_config.imu_init_num = declare("imu_init_num", m_builder_config.imu_init_num);
  m_builder_config.near_search_num = declare("near_search_num", m_builder_config.near_search_num);
  m_builder_config.gravity_align = declare("gravity_align", m_builder_config.gravity_align);
  m_builder_config.gravity_init_cov =
    declare("gravity_init_cov", m_builder_config.gravity_init_cov);
  m_builder_config.esti_il = declare("esti_il", m_builder_config.esti_il);

  // IMU <- lidar extrinsic. Flat double arrays because ROS parameters have no
  // nested / matrix type; validateConfig() has their lengths and that r_il is
  // a rotation (the old yaml-cpp path indexed r_il_vec[8] unchecked).
  m_t_il_param = declare(
    "t_il", std::vector<double>{
              m_builder_config.t_il.x(), m_builder_config.t_il.y(), m_builder_config.t_il.z()});
  m_r_il_param = declare("r_il", std::vector<double>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
  if (m_t_il_param.size() == 3) {
    m_builder_config.t_il << m_t_il_param[0], m_t_il_param[1], m_t_il_param[2];
  }
  if (m_r_il_param.size() == 9) {
    m_builder_config.r_il << m_r_il_param[0], m_r_il_param[1], m_r_il_param[2], m_r_il_param[3],
      m_r_il_param[4], m_r_il_param[5], m_r_il_param[6], m_r_il_param[7], m_r_il_param[8];
  }

  validateConfig();

  // Not an error: both clouds are still what their own strides say.
  if (
    m_node_config.dense_filter_num > 0 &&
    m_node_config.dense_filter_num < m_builder_config.lidar_filter_num &&
    m_builder_config.lidar_filter_num % m_node_config.dense_filter_num != 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "[PointLIONode] dense_filter_num %d does not divide lidar_filter_num %d: body_cloud_dense "
      "will not contain every body_cloud point",
      m_node_config.dense_filter_num, m_builder_config.lidar_filter_num);
  }
}

// The robot's sensors (2026-11-29): the lidar's message type, the IMU's units
// and where it clips, the range under which a return is the robot itself, the
// IMU <- lidar extrinsic. They live in params/models/<robot_model>.yaml only
// (config/models/model_keys.yaml), and the struct defaults are the G23's: a
// Lynx M20 that came up without its imu_acc_scale would read gravity as
// ~98 m/s^2 and without its lidar_type subscribe to a message nobody sends,
// with nothing said. The launch refuses a model with no file, and
// test_model_overlays.py a tracked file with a key missing; this is the same
// rule where the node itself reads them, for a file edited on the robot or
// named by hand (model_params_file:=), which neither of those sees. All that
// are missing are named at once.
void PointLIONode::requireSensorKeys()
{
  const auto & overrides = this->get_node_parameters_interface()->get_parameter_overrides();
  std::string missing;
  for (const char * key : kSensorKeys) {
    if (overrides.count(key) == 0) missing += std::string(missing.empty() ? "" : ", ") + key;
  }
  if (!missing.empty()) {
    throw std::invalid_argument(
      "the robot's sensor parameters are not set: " + missing +
      ". They have no default (the code's values are one robot's, not this one's): start the node "
      "through pointlio.launch.py, which loads params/models/<robot_model>.yaml, and check that "
      "file sets every one of them");
  }
}

// Every value the node cannot run on, named together: a crash, a loop that
// never ends, or an estimate that is wrong with nothing to show for it. Not a
// judgement of tuning -- a near_search_num of 3 fits every plane exactly and
// is a poor choice, not a meaningless one. The scan merger's own values are
// its constructor's (ScanMerger::Config::check()).
void PointLIONode::validateConfig() const
{
  std::vector<std::string> problems;
  auto require = [&problems](bool ok, const std::string & what) {
    if (!ok) problems.push_back(what);
  };
  auto num = [](double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%g", v);
    return std::string(buf);
  };
  const Config & c = m_builder_config;

  // The input
  require(
    m_node_config.lidar_type == 0 || m_node_config.lidar_type == 1,
    "lidar_type " + std::to_string(m_node_config.lidar_type) +
      " must be 0 (Livox CustomMsg) or 1 (PointCloud2): anything else was read as a Livox");
  require(
    c.lidar_filter_num >= 1, "lidar_filter_num " + std::to_string(c.lidar_filter_num) +
                               " must be >= 1: it is the stride raw points are kept by");
  require(
    c.lidar_min_range >= 0.0 && c.lidar_min_range < c.lidar_max_range,
    "lidar_min_range " + num(c.lidar_min_range) + " and lidar_max_range " + num(c.lidar_max_range) +
      " must be 0 <= min < max, m: otherwise no point is kept");
  require(
    m_node_config.imu_acc_scale > 0.0,
    "imu_acc_scale " + num(m_node_config.imu_acc_scale) +
      " must be > 0: it turns the IMU's units into m/s^2 (9.81 from g, 1.0 from m/s^2)");
  require(
    c.satu_gyro > 0.0 && c.satu_acc > 0.0,
    "satu_gyro " + num(c.satu_gyro) + " and satu_acc " + num(c.satu_acc) +
      " must be > 0: an axis at or over them is left out of the update, so every one would be");

  // The filter
  require(
    c.imu_init_num >= 1, "imu_init_num " + std::to_string(c.imu_init_num) +
                           " must be >= 1: the static init averages that many IMU samples");
  require(
    c.near_search_num >= 3, "near_search_num " + std::to_string(c.near_search_num) +
                              " must be >= 3: a plane is fitted to that many map neighbours");
  require(
    c.batch_max_points >= 1, "batch_max_points " + std::to_string(c.batch_max_points) +
                               " must be >= 1: it is the size a point group is updated in");
  require(
    c.imu_meas_omg_cov > 0.0 && c.imu_meas_acc_cov > 0.0 && c.lidar_meas_cov > 0.0,
    "imu_meas_omg_cov " + num(c.imu_meas_omg_cov) + ", imu_meas_acc_cov " +
      num(c.imu_meas_acc_cov) + " and lidar_meas_cov " + num(c.lidar_meas_cov) +
      " must be > 0: a measurement with no noise makes the update's matrix singular");
  // A negative covariance would make P indefinite and the update gains meaningless.
  require(
    c.gravity_init_cov >= 0.0,
    "gravity_init_cov " + num(c.gravity_init_cov) + " must be >= 0 (0 holds gravity fixed)");

  // The local map (IVoxMap): a zero resolution is a division by zero in every
  // key, a capacity under one grid drops the map as it is built, and an
  // unknown neighbourhood would search the point's own grid alone.
  require(c.map_resolution > 0.0, "map_resolution " + num(c.map_resolution) + " must be > 0, m");
  require(
    c.map_grid_resolution > 0.0,
    "map_grid_resolution " + num(c.map_grid_resolution) + " must be > 0, m");
  require(
    c.map_capacity >= 1, "map_capacity " + std::to_string(c.map_capacity) + " must be >= 1 grid");
  require(
    c.map_nearby == 0 || c.map_nearby == 6 || c.map_nearby == 18 || c.map_nearby == 26,
    "map_nearby " + std::to_string(c.map_nearby) + " must be 0, 6, 18 or 26");

  // The extrinsic. A matrix that is not a rotation scales or shears every
  // point before it is matched, and the filter would only show it as a
  // residual that never comes down: nine numbers typed by hand (the M20's are
  // fitted, to nine decimals), so a slipped digit or a lost sign is said here.
  // 1e-4 is a digit in the fourth decimal; a rounded rotation is ~1e-9.
  require(
    m_t_il_param.size() == 3,
    "t_il needs 3 elements (x y z, m), got " + std::to_string(m_t_il_param.size()));
  if (m_r_il_param.size() != 9) {
    problems.push_back(
      "r_il needs 9 elements (a row-major 3x3), got " + std::to_string(m_r_il_param.size()));
  } else {
    const double off = (c.r_il.transpose() * c.r_il - M3D::Identity()).norm();
    const double det = c.r_il.determinant();
    require(
      off < kRotationTolerance && det > 0.0,
      "r_il is not a rotation matrix: |R^T R - I| = " + num(off) + " (under " +
        num(kRotationTolerance) + " allowed), det = " + num(det) +
        " (+1 for a rotation) -- a mistyped digit or sign in its nine values?");
  }

  if (problems.empty()) return;
  std::string all = std::to_string(problems.size()) + " parameter value(s) the node cannot run on:";
  for (const auto & p : problems) all += "\n  - " + p;
  throw std::invalid_argument(all);
}

void PointLIONode::imuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  // only use to store imu data into data structure
  std::lock_guard<std::mutex> lock(m_state_data.imu_mutex);
  double timestamp = getSec(msg->header);
  if (timestamp < m_state_data.last_imu_time) {
    RCLCPP_WARN(this->get_logger(), "[PointLIONode][%s] IMU Message is out of order", __func__);
    std::deque<IMUData>().swap(m_state_data.imu_buffer);
  } else if (
    m_state_data.last_imu_time >= 0.0 && timestamp - m_state_data.last_imu_time > kImuGapWarnSec) {
    // A hole in the IMU stream is otherwise invisible: processIMU just
    // predicts across a longer dt with no measurement. 30 ms, not "one missed
    // 5 ms period", because the MID360 itself stamps up to ~23 ms apart a few
    // times an hour (3 in the 30 min of dp1f_1012); a reader-history overflow
    // loses whole bursts, well past that.
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "[PointLIONode][%s] IMU gap of %.1f ms (samples lost before this node?)", __func__,
      (timestamp - m_state_data.last_imu_time) * 1000.0);
  }

  // push latest imu data into imu_buffer
  m_state_data.imu_buffer.emplace_back(
    V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z) *
      m_node_config.imu_acc_scale,
    V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z), timestamp);
  m_state_data.last_imu_time = timestamp;
}

DecimateOptions PointLIONode::decimateOptions() const
{
  DecimateOptions options;
  options.filter_num = m_builder_config.lidar_filter_num;
  options.dense_filter_num = m_node_config.dense_filter_num;
  options.min_range = m_builder_config.lidar_min_range;
  options.max_range = m_builder_config.lidar_max_range;
  return options;
}

void PointLIONode::lidarCB(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
{
  const ConvertedCloud in = livox2PCL(*msg, decimateOptions());
  if (in.cloud->empty()) {
    warnEmptyScan(msg->point_num);
    return;
  }
  std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
  enqueueScan(LidarScan{getSec(msg->header), in.cloud, in.dense});
}

void PointLIONode::pc2CB(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  const bool want_sources = m_scan_merger && m_scan_merger->numSources() > 0;
  const ConvertedCloud in = pc2ToPCL(
    *msg, decimateOptions(), m_node_config.lidar_time_field,
    want_sources ? m_node_config.lidar_source_field : std::string());
  // Before either input below: with nothing kept there is nothing for the
  // merger to cut, and a scan with no point must not reach lidar_buffer.
  if (in.cloud->empty()) {
    warnEmptyScan(static_cast<std::size_t>(msg->width) * msg->height);
    return;
  }

  if (want_sources && in.sources.size() != in.cloud->size() && !m_source_field_missing_logged) {
    // Named in the params and not in the cloud (or not an integer): said once.
    // The merger then sees no source move, so every one goes down after
    // lidar_source_timeout and it falls back to the fixed holdback.
    RCLCPP_ERROR(
      this->get_logger(),
      "[PointLIONode][%s] lidar_source_field '%s' is not an integer field of %s (its fields: "
      "%s); the lidars cannot be told apart, so every scan waits the full lidar_merge_holdback "
      "(%.0f ms)",
      __func__, m_node_config.lidar_source_field.c_str(), m_pc2_sub->get_topic_name(),
      fieldNames(*msg).c_str(), m_node_config.merger.holdback * 1e3);
    m_source_field_missing_logged = true;
  }

  if (m_scan_merger && in.times.size() == in.cloud->size()) {
    ingestStream(in);
    return;
  }
  if (m_scan_merger && !m_time_field_missing_logged) {
    // Named in the params and not in the cloud (or not a float64): said once,
    // with what the cloud does carry, and the message is taken whole below.
    RCLCPP_ERROR(
      this->get_logger(),
      "[PointLIONode][%s] lidar_time_field '%s' is not a float64 field of %s (its fields: %s); "
      "every message is taken as one moment at its header stamp instead, with no motion "
      "compensation",
      __func__, m_node_config.lidar_time_field.c_str(), m_pc2_sub->get_topic_name(),
      fieldNames(*msg).c_str());
    m_time_field_missing_logged = true;
  }
  ingestWhole(getSec(msg->header), in.cloud, in.dense);
}

// A cloud with per-point time: not one scan but a piece of the point stream,
// which the merger cuts into scans by time (ScanMerger has why a message
// cannot be taken whole). Each scan's stamp is its window's start and its
// points' curvature their own offset into it, what lidarCB hands on for a
// Livox.
void PointLIONode::ingestStream(const ConvertedCloud & in)
{
  std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
  std::vector<ScanMerger::Scan> scans;
  ScanMerger::Timed dense_in;
  if (in.dense != in.cloud && in.dense_times.size() == in.dense->size()) {
    dense_in = {in.dense, &in.dense_times};
  }
  // The sources as they came: empty (none asked for, or the cloud lacks the
  // field) moves no source, which the merger reads off their length.
  ScanMerger::Timed sparse_in{in.cloud, &in.times};
  sparse_in.sources = &in.sources;
  m_scan_merger->add(sparse_in, dense_in, scans);
  for (const auto & e : m_scan_merger->takeEvents()) {
    if (e.up) {
      RCLCPP_INFO(
        this->get_logger(),
        "[PointLIONode][%s] lidar %s is back after %.1f s without points; scans wait for it "
        "again",
        __func__, sourceName(e.source).c_str(), e.seconds);
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "[PointLIONode][%s] lidar %s: its newest point is %.2f s behind the newest of all "
        "(lidar_source_timeout %.2f s); scans no longer wait for it and are made without it "
        "until it is back -- is that lidar running?",
        __func__, sourceName(e.source).c_str(), e.seconds, m_node_config.merger.source_timeout);
    }
  }
  // The merger hands on no scan without a point.
  for (auto & scan : scans) enqueueScan(std::move(scan));
}

// A PointCloud2 with no per-point time (curvature = 0): every point in the
// scan shares one timestamp, so the point-by-point update degenerates into a
// single batch update per scan (no distortion compensation).
void PointLIONode::ingestWhole(
  double stamp, const CloudType::Ptr & cloud, const CloudType::Ptr & dense)
{
  RCLCPP_WARN_ONCE(
    this->get_logger(),
    "[PointLIONode][%s] PointCloud2 input has no per-point time; Point-LIO degrades to "
    "one batch update per scan",
    __func__);
  std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
  enqueueScan(LidarScan{stamp, cloud, dense});
}

void PointLIONode::enqueueScan(LidarScan scan)
{
  if (scan.start_time < m_state_data.last_lidar_time) {
    RCLCPP_WARN(
      this->get_logger(),
      "[PointLIONode][%s] Lidar Message is out of order: a scan at %.3f s after one at %.3f s; "
      "dropping the %zu still buffered",
      __func__, scan.start_time, m_state_data.last_lidar_time, m_state_data.lidar_buffer.size());
    m_state_data.lidar_buffer.clear();
  }
  m_state_data.last_lidar_time = scan.start_time;
  m_state_data.lidar_buffer.push_back(std::move(scan));
}

void PointLIONode::warnEmptyScan(std::size_t raw_points)
{
  RCLCPP_WARN_THROTTLE(
    this->get_logger(), *this->get_clock(), 1000,
    "[PointLIONode][%s] lidar message dropped: none of its %zu points was kept (1 in "
    "lidar_filter_num %d, within lidar_min_range %.2f .. lidar_max_range %.2f m) -- is the lidar "
    "covered, or the range wrong? The filter stands at the last scan until one with points "
    "comes",
    __func__, raw_points, m_builder_config.lidar_filter_num, m_builder_config.lidar_min_range,
    m_builder_config.lidar_max_range);
}

bool PointLIONode::syncPackage()
{
  // Both buffers, for the whole function: the sensor callbacks append to them
  // from the other executor thread. scoped_lock takes the pair deadlock-free;
  // the callbacks and resetCB only ever hold one at a time. Held across the
  // sort below, which is a few thousand points and cheaper than juggling the
  // cloud out from under the lock.
  std::scoped_lock lock(m_state_data.lidar_mutex, m_state_data.imu_mutex);

  if (m_state_data.imu_buffer.empty() || m_state_data.lidar_buffer.empty()) return false;

  // A lidar frame is not processed as soon as it arrives; it has to wait until the IMU data
  // has caught up to the end-of-scan time.
  if (!m_state_data.lidar_pushed) {
    // The backlog guard (NodeConfig::max_lidar_backlog): drop the oldest scans
    // while the buffer spans too much, at most max_lidar_skip of them before
    // the next one is processed. Only lidar_buffer is touched -- the skipped
    // scans' IMU samples are drained into this package below, so the filter
    // runs through the gap on the IMU. Measured on the lidar's own stamps,
    // never against the wall clock, which the sensor's need not share.
    if (m_node_config.max_lidar_backlog > 0.0) {
      auto span = [this]() {
        return m_state_data.lidar_buffer.back().start_time -
               m_state_data.lidar_buffer.front().start_time;
      };
      m_backlog_max_seen = std::max(m_backlog_max_seen, span());
      int skipped = 0;
      while (skipped < m_node_config.max_lidar_skip && m_state_data.lidar_buffer.size() > 1 &&
             span() > m_node_config.max_lidar_backlog) {
        m_state_data.lidar_buffer.pop_front();
        ++skipped;
      }
      m_backlog_skipped += skipped;
    }

    m_package.cloud = m_state_data.lidar_buffer.front().cloud;
    m_package.dense_cloud = m_state_data.lidar_buffer.front().dense;

    // The point cloud's curvature field holds each point's timestamp. Sorting makes the last
    // point of the cloud the latest one; otherwise it is merely the last element of the array,
    // with no relation to time.
    std::sort(
      m_package.cloud->points.begin(), m_package.cloud->points.end(),
      [](PointType & p1, PointType & p2) { return p1.curvature < p2.curvature; });

    m_package.cloud_start_time = m_state_data.lidar_buffer.front().start_time;
    m_package.cloud_end_time =
      m_package.cloud_start_time + m_package.cloud->points.back().curvature / 1000.0;
    m_state_data.lidar_pushed = true;
  }

  // Wait while the IMU data does not yet cover the whole point cloud frame (the point-by-point
  // update needs the IMU events for the entire frame)
  if (m_state_data.last_imu_time < m_package.cloud_end_time) return false;

  // Clear and release the IMU data held in m_package
  Vec<IMUData>().swap(m_package.imus);

  // Pull out the IMU data this frame needs and drain it from imu_buffer
  while (!m_state_data.imu_buffer.empty() &&
         m_state_data.imu_buffer.front().time < m_package.cloud_end_time) {
    // Push the IMU samples this frame needs into m_package.
    m_package.imus.emplace_back(m_state_data.imu_buffer.front());
    m_state_data.imu_buffer.pop_front();
  }

  // Drop the lidar frame that has just been consumed
  m_state_data.lidar_buffer.pop_front();
  m_state_data.lidar_pushed = false;
  return true;
}

void PointLIONode::publishCloud(
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub, CloudType::Ptr cloud,
  std::string frame_id, const double & time)
{
  if (pub->get_subscription_count() <= 0) return;
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(*cloud, cloud_msg);
  cloud_msg.header.frame_id = frame_id;
  cloud_msg.header.stamp = getTime(time);
  pub->publish(cloud_msg);
}

void PointLIONode::publishCompactCloud(
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub, const CloudType & cloud,
  const std::string & frame_id, const double & time)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = getTime(time);
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(
    4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
    sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(cloud.size());
  msg.height = 1;
  msg.width = static_cast<uint32_t>(cloud.size());
  msg.is_dense = true;
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z"),
    in(msg, "intensity");
  for (const auto & p : cloud.points) {
    *x = p.x;
    *y = p.y;
    *z = p.z;
    *in = p.intensity;
    ++x;
    ++y;
    ++z;
    ++in;
  }
  pub->publish(msg);
}

void PointLIONode::publishOdometry(
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub, std::string frame_id,
  std::string child_frame, const double & time)
{
  if (odom_pub->get_subscription_count() <= 0) return;
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = frame_id;
  odom.header.stamp = getTime(time);
  odom.child_frame_id = child_frame;
  odom.pose.pose.position.x = m_kf->x().t_wi.x();
  odom.pose.pose.position.y = m_kf->x().t_wi.y();
  odom.pose.pose.position.z = m_kf->x().t_wi.z();
  Eigen::Quaterniond q(m_kf->x().r_wi);
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();

  V3D vel = m_kf->x().r_wi.transpose() * m_kf->x().v;
  odom.twist.twist.linear.x = vel.x();
  odom.twist.twist.linear.y = vel.y();
  odom.twist.twist.linear.z = vel.z();

  // The output model estimates angular velocity directly, so publish it as well
  odom.twist.twist.angular.x = m_kf->x().omg.x();
  odom.twist.twist.angular.y = m_kf->x().omg.y();
  odom.twist.twist.angular.z = m_kf->x().omg.z();
  odom_pub->publish(odom);
}

void PointLIONode::broadCastTF(
  std::shared_ptr<tf2_ros::TransformBroadcaster> broad_caster, std::string frame_id,
  std::string child_frame, const double & time)
{
  geometry_msgs::msg::TransformStamped transformStamped;
  transformStamped.header.frame_id = frame_id;
  transformStamped.child_frame_id = child_frame;
  transformStamped.header.stamp = getTime(time);

  // The subscript wi reads w <- i, right to left: "from i to w". Likewise r_il is i <- l
  // (lidar -> IMU). The full chain: lidar frame --T_il--> IMU frame --T_wi--> world frame
  Eigen::Quaterniond q(m_kf->x().r_wi);
  V3D t = m_kf->x().t_wi;

  transformStamped.transform.translation.x = t.x();
  transformStamped.transform.translation.y = t.y();
  transformStamped.transform.translation.z = t.z();
  transformStamped.transform.rotation.x = q.x();
  transformStamped.transform.rotation.y = q.y();
  transformStamped.transform.rotation.z = q.z();
  transformStamped.transform.rotation.w = q.w();
  broad_caster->sendTransform(transformStamped);
}

void PointLIONode::timerCB()
{
  const bool synced = syncPackage();
  // Every tick, not only the ones that process a scan: the all-clear has to
  // go out while the node is idle between scans too.
  reportBacklog();
  reportHealth();
  if (!synced) return;

  auto t1 = std::chrono::steady_clock::now();
  // Read before process(): the frame that reaches MAPPING is MAP_INIT's,
  // which only seeds the map and has no lidar update to report.
  const bool mapping = m_builder->status() == BuilderStatus::MAPPING;
  m_builder->process(m_package);
  auto t2 = std::chrono::steady_clock::now();
  if (m_builder->status() == BuilderStatus::MAPPING) publishResults();
  auto t3 = std::chrono::steady_clock::now();
  if (mapping) {
    recordHealth(std::chrono::duration<double, std::milli>(t3 - t1).count());
  }

  // Both numbers, because the total is the real per-scan budget: a scan
  // every 100 ms, so a total that stays above that means lidar_buffer grows
  // without bound. It used to print process() alone, which hid the deskews
  // and the cloud conversions behind a smaller number.
  if (m_node_config.print_time_cost) {
    using ms = std::chrono::duration<double, std::milli>;
    RCLCPP_WARN(
      this->get_logger(), "Time cost: process %.2f ms, total %.2f ms", ms(t2 - t1).count(),
      ms(t3 - t1).count());
  }
}

void PointLIONode::reportBacklog()
{
  const auto now = std::chrono::steady_clock::now();
  const double window = std::chrono::duration<double>(now - m_last_backlog_report).count();
  if (window < kBacklogReportSec) return;
  // The odometry is late by at least the backlog, and nothing downstream can
  // see that (every stamp is the scan's own), so this line is the only place
  // it shows.
  if (m_backlog_skipped > 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "[PointLIONode][%s] lidar backlog up to %.2f s (max_lidar_backlog %.2f s): skipped %d "
      "scans in the last %.0f s, the IMU fused across each gap. Point-LIO is not keeping up with "
      "the lidar -- is the CPU saturated?",
      __func__, m_backlog_max_seen, m_node_config.max_lidar_backlog, m_backlog_skipped, window);
    m_backlog_warned = true;
  } else if (m_backlog_warned) {
    RCLCPP_INFO(
      this->get_logger(),
      "[PointLIONode][%s] lidar backlog back under max_lidar_backlog: no scan skipped in the "
      "last %.0f s",
      __func__, window);
    m_backlog_warned = false;
  }
  m_backlog_skipped = 0;
  m_backlog_max_seen = 0.0;
  m_last_backlog_report = now;

  // The scan merger's losses over the same window. A late point is one whose
  // scan had already gone to the filter: dropped, since the filter cannot step
  // back to it, so the map and the odometry are that lidar's short for the
  // moment.
  if (m_scan_merger) {
    ScanMerger::Stats stats;
    {
      std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
      stats = m_scan_merger->takeStats();
    }
    if (stats.late_points > 0) {
      RCLCPP_WARN(
        this->get_logger(),
        "[PointLIONode][%s] %zu of %zu lidar points (%.1f %%) in the last %.0f s came after "
        "their scan had gone to the filter, up to %.0f ms behind it, and were dropped: a lidar's "
        "points are arriving later than lidar_merge_holdback (%.0f ms) waits for",
        __func__, stats.late_points, stats.points, 100.0 * stats.late_points / stats.points, window,
        stats.max_late * 1e3, m_node_config.merger.holdback * 1e3);
    }
    if (stats.unmatched_points > 0) {
      RCLCPP_WARN(
        this->get_logger(),
        "[PointLIONode][%s] %zu of %zu lidar points in the last %.0f s had a %s outside every "
        "range of lidar_source_bounds, or none: they are kept, but no lidar's progress is read "
        "from them -- has the sensor's numbering changed?",
        __func__, stats.unmatched_points, stats.points, window,
        m_node_config.lidar_source_field.c_str());
    }
    if (stats.restarts > 0) {
      RCLCPP_WARN(
        this->get_logger(),
        "[PointLIONode][%s] the lidar's point times went back by more than %.1f s %zu time(s) "
        "in the last %.0f s (a bag played again, or the sensor's clock was set): the scan "
        "merger started over on the new times",
        __func__, m_scan_merger->config().restart_gap, stats.restarts, window);
    }
  }
}

void PointLIONode::recordHealth(double cost_ms)
{
  const ScanHealth & s = m_builder->health();
  HealthWindow & w = m_health;
  ++w.scans;
  w.points += s.lidar.points;
  w.near += s.lidar.near;
  w.effective += s.lidar.effective;
  w.residual_sum += s.lidar.residual_sum;
  if (s.lidar.points > 0) {
    w.effective_ratio_min =
      std::min(w.effective_ratio_min, static_cast<double>(s.lidar.effective) / s.lidar.points);
  }
  w.chunks += s.lidar.chunks;
  w.chunks_updated += s.lidar.chunks_updated;
  if (s.lidar.chunks_updated == 0) ++w.scans_without_update;
  w.imu_samples += s.imu_samples;
  w.acc_saturated += s.acc_saturated;
  w.gyro_saturated += s.gyro_saturated;
  w.acc_abs_max = std::max(w.acc_abs_max, s.acc_abs_max);
  w.gyro_abs_max = std::max(w.gyro_abs_max, s.gyro_abs_max);
  // At the end of the scan, the stamp lio_odom carries. World frame, so this
  // is the speed over ground a diverging filter runs away with.
  w.speed_max = std::max(w.speed_max, m_kf->x().v.norm());
  w.cost_ms_sum += cost_ms;
  w.cost_ms_max = std::max(w.cost_ms_max, cost_ms);
  m_health_seen_mapping = true;
}

// The `lio health:` line (NodeConfig::health_*). Every number the filter
// already has; nothing here feeds back into it. The reasons a line is a WARN
// are appended after " -- ", each with the number that tripped it, so
// `grep 'lio health'` reads as the node's timeline and `grep -- 'lio health.* -- '`
// as its trouble.
void PointLIONode::reportHealth()
{
  if (m_node_config.health_summary_period <= 0.0) return;
  const auto now = std::chrono::steady_clock::now();
  const double window = std::chrono::duration<double>(now - m_last_health_report).count();
  if (window < m_node_config.health_summary_period) return;
  m_last_health_report = now;
  const HealthWindow w = m_health;
  m_health = HealthWindow();

  // No scan in a whole window. Once, until scans come back: it repeats
  // nothing the first line did not say. The buffers tell the causes apart --
  // no lidar (lidar 0), the IMU not yet covering the scan's end (lidar > 0),
  // a reset re-initialising (IMU_INIT).
  if (w.scans == 0) {
    if (m_health_seen_mapping && !m_health_idle_warned) {
      size_t lidar_n = 0, imu_n = 0;
      {
        std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
        lidar_n = m_state_data.lidar_buffer.size();
      }
      {
        std::lock_guard<std::mutex> lock(m_state_data.imu_mutex);
        imu_n = m_state_data.imu_buffer.size();
      }
      const BuilderStatus status = m_builder->status();
      RCLCPP_WARN(
        this->get_logger(),
        "lio health: no scan processed in the last %.1f s (status %s, lidar buffer %zu scans, "
        "IMU buffer %zu samples): no lidar arriving, or the IMU not covering the scan's end",
        window,
        status == BuilderStatus::MAPPING    ? "MAPPING"
        : status == BuilderStatus::MAP_INIT ? "MAP_INIT"
                                            : "IMU_INIT",
        lidar_n, imu_n);
      m_health_idle_warned = true;
    }
    return;
  }
  if (m_health_idle_warned) {
    RCLCPP_INFO(this->get_logger(), "lio health: scans processed again");
    m_health_idle_warned = false;
  }

  const double points = std::max<long>(w.points, 1);
  const double near_pct = 100.0 * w.near / points;
  const double eff_pct = 100.0 * w.effective / points;
  const double res_cm = w.effective > 0 ? 100.0 * w.residual_sum / w.effective : 0.0;
  // The 1-sigma of position (cm) and attitude (deg) from P's r_wi / t_wi
  // blocks: how sure the filter is. A collapse towards zero while the
  // residuals grow is an over-confident filter ignoring its measurements.
  const M30D & P = m_kf->P();
  const double std_p_cm = 100.0 * std::sqrt(std::max(0.0, P(3, 3) + P(4, 4) + P(5, 5)));
  const double std_r_deg = std::sqrt(std::max(0.0, P(0, 0) + P(1, 1) + P(2, 2))) * 180.0 / M_PI;
  const State & x = m_kf->x();
  const IVoxMap & map = m_builder->lidar_processor()->map();

  std::string reasons;
  auto add = [&reasons](const std::string & r) {
    reasons += reasons.empty() ? " -- " : "; ";
    reasons += r;
  };
  char buf[256];
  if (w.speed_max > m_node_config.health_max_speed) {
    std::snprintf(
      buf, sizeof(buf), "speed %.2f m/s over health.max_speed %.2f", w.speed_max,
      m_node_config.health_max_speed);
    add(buf);
  }
  if (w.acc_saturated > 0) {
    std::snprintf(
      buf, sizeof(buf), "%d IMU samples with |acc| %.1f >= satu_acc %.1f dropped from the update",
      w.acc_saturated, w.acc_abs_max, m_builder_config.satu_acc);
    add(buf);
  }
  if (w.gyro_saturated > 0) {
    std::snprintf(
      buf, sizeof(buf), "%d IMU samples with |gyro| %.2f >= satu_gyro %.2f dropped from the update",
      w.gyro_saturated, w.gyro_abs_max, m_builder_config.satu_gyro);
    add(buf);
  }
  if (w.scans_without_update > 0) {
    std::snprintf(
      buf, sizeof(buf), "%d of %d scans matched no plane (IMU only)", w.scans_without_update,
      w.scans);
    add(buf);
  }
  if (
    m_node_config.health_min_effective_ratio > 0.0 &&
    w.effective_ratio_min < m_node_config.health_min_effective_ratio) {
    std::snprintf(
      buf, sizeof(buf), "effective ratio down to %.0f%% under health.min_effective_ratio %.0f%%",
      100.0 * w.effective_ratio_min, 100.0 * m_node_config.health_min_effective_ratio);
    add(buf);
  }

  // One line, fields in a fixed order for grep / awk:
  //  scans in the window | mean points per scan, near / effective share of
  //  them, the worst scan's effective share, mean |residual| | update chunks
  //  with a match / all | IMU samples, saturated samples, largest |axis| |
  //  speed now and the window's max | position / attitude 1-sigma | bias and
  //  gravity norms | timerCB cost per scan | the local map's grids, points,
  //  the grids its LRU has dropped and the points it refused because their
  //  voxel was taken, both since the last reset (last, so a parser of the
  //  older lines keeps its field positions; refused came after evicted) |
  //  with a scan merger, its mean and longest wait (appended below).
  const double scans = w.scans;
  char line[512];
  std::snprintf(
    line, sizeof(line),
    "lio health: %d scans in %.1f s | pts %.0f near %.0f%% eff %.0f%% (min %.0f%%) res %.2f cm | "
    "chunks %d/%d | imu %d sat acc %d gyro %d max |a| %.1f |w| %.2f | v %.2f max %.2f m/s | "
    "std p %.2f cm r %.3f deg | |ba| %.3f |bg| %.4f |g| %.3f | cost %.1f max %.1f ms | "
    "map %zu grids %zu pts evicted %zu refused %zu",
    w.scans, window, w.points / scans, near_pct, eff_pct, 100.0 * w.effective_ratio_min, res_cm,
    w.chunks_updated, w.chunks, w.imu_samples, w.acc_saturated, w.gyro_saturated, w.acc_abs_max,
    w.gyro_abs_max, x.v.norm(), w.speed_max, std_p_cm, std_r_deg, x.ba.norm(), x.bg.norm(),
    x.g.norm(), w.cost_ms_sum / scans, w.cost_ms_max, map.numGrids(), map.numPoints(),
    map.numEvicted(), map.numRefused());
  // The scan merger's wait, last for the same reason: how far the newest
  // point was past each scan's end when it went to the filter, in point time
  // -- how much older the odometry is for waiting on a late lidar.
  std::string merge_wait;
  if (m_scan_merger) {
    ScanMerger::Wait wait;
    {
      std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
      wait = m_scan_merger->takeWait();
    }
    if (wait.scans > 0) {
      std::snprintf(
        buf, sizeof(buf), " | merge wait %.0f max %.0f ms", 1e3 * wait.sum / wait.scans,
        1e3 * wait.max);
      merge_wait = buf;
    }
  }
  if (reasons.empty()) {
    RCLCPP_INFO(this->get_logger(), "%s%s", line, merge_wait.c_str());
  } else {
    RCLCPP_WARN(this->get_logger(), "%s%s%s", line, merge_wait.c_str(), reasons.c_str());
  }
}

void PointLIONode::publishResults()
{
  // The stamp resetCB hands back to pgo, recorded HERE rather than inside
  // publishOdometry: that one returns early when nothing is subscribed, and
  // the ordering gate must not depend on who happens to be listening. Past
  // this gate the frame is one the solution accepted, which is exactly what
  // "the last sample of the old run" has to mean.
  m_last_odom_time = m_package.cloud_end_time;

  broadCastTF(
    m_tf_broadcaster, m_node_config.world_frame, m_node_config.body_frame,
    m_package.cloud_end_time);

  publishOdometry(
    m_odom_pub, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);

  // Every published cloud is motion-compensated into the body frame at
  // cloud_end_time (MapBuilder::deskewToEndBody), the stamp and frame lio_odom
  // carries, so a consumer that pairs the two gets a scan that agrees with the
  // pose. Each deskew is skipped when nobody takes its output.
  const bool want_body = m_body_cloud_pub->get_subscription_count() > 0 ||
                         m_world_cloud_pub->get_subscription_count() > 0;
  CloudType::Ptr body_cloud;
  if (want_body) {
    body_cloud = m_builder->deskewToEndBody(m_package.cloud, m_package.cloud_start_time);
    publishCloud(m_body_cloud_pub, body_cloud, m_node_config.body_frame, m_package.cloud_end_time);
    // world_cloud: the same deskewed scan put in the world with the end pose.
    CloudType::Ptr world_cloud =
      m_builder->lidar_processor()->transformCloud(body_cloud, m_kf->x().r_wi, m_kf->x().t_wi);
    publishCloud(
      m_world_cloud_pub, world_cloud, m_node_config.world_frame, m_package.cloud_end_time);
  }
  if (m_body_cloud_dense_pub->get_subscription_count() > 0 && m_package.dense_cloud) {
    CloudType::Ptr dense =
      (m_package.dense_cloud == m_package.cloud && body_cloud)
        ? body_cloud
        : m_builder->deskewToEndBody(m_package.dense_cloud, m_package.cloud_start_time);
    publishCompactCloud(
      m_body_cloud_dense_pub, *dense, m_node_config.body_frame, m_package.cloud_end_time);
  }
}

// Throw the whole solution away and start over, in place.
//
// Everything below mirrors the constructor -- deliberately, because the
// constructor is the only definition of "a node that has not mapped anything
// yet" and a second, subtly different one would drift from it. The order
// matters twice: last_odom_time is read before anything is cleared (it is the
// answer), and the builder is replaced last (dropping it releases the old
// LidarProcessor and its map, a hash map freed in place).
//
// NO LOCK against timerCB, and that is load-bearing: this service and the
// timer are both in the node's default MutuallyExclusive group, so timerCB
// cannot be halfway through MapBuilder::process() while the builder is swapped
// out, even under main()'s MultiThreadedExecutor. Moving this service (or the
// timer) into another callback group breaks that and needs a mutex shared with
// timerCB around m_builder / m_kf / m_package. The two sensor mutexes below are
// a different matter: the subscription callbacks have their own group and run
// concurrently with this handler on the other thread (since 2026-10). A
// sample that lands between the buffer clear and the builder swap goes into
// the new run's buffer, which is where it belongs -- the robot is standing
// still for the re-init anyway.
void PointLIONode::resetCB(
  const std::shared_ptr<syncai_common::srv::ResetLIO::Request> request,
  std::shared_ptr<syncai_common::srv::ResetLIO::Response> response)
{
  (void)request;  // empty by design -- a reset is not a reconfigure

  // First, before any of it is invalidated: this is the whole point of the
  // call for pgo, and everything after this line destroys the state that
  // produced it.
  response->last_odom_time = m_last_odom_time;

  {
    std::lock_guard<std::mutex> lock(m_state_data.imu_mutex);
    std::deque<IMUData>().swap(m_state_data.imu_buffer);
    m_state_data.last_imu_time = -1.0;
  }

  {
    std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
    std::deque<LidarScan>().swap(m_state_data.lidar_buffer);
    m_state_data.last_lidar_time = -1.0;
    // The points still waiting for their scan belong to the old run too
    if (m_scan_merger) m_scan_merger->reset();
  }

  // Easy to miss and it silently defeats the timestamp gate: syncPackage()
  // only refills m_package while lidar_pushed is false. A reset landing
  // between "package assembled" and "package consumed" would otherwise leave
  // this true, so the first frame of the NEW run reuses the old package --
  // including its cloud_end_time -- and publishes new-run odometry carrying an
  // old-run stamp, which is precisely the message pgo's gate is meant to drop.
  m_state_data.lidar_pushed = false;
  Vec<IMUData>().swap(m_package.imus);
  m_package.cloud.reset();
  m_package.dense_cloud.reset();
  m_package.cloud_start_time = 0.0;
  m_package.cloud_end_time = 0.0;

  // The reset proper. Same two lines as the constructor: MapBuilder's ctor
  // re-runs setConfig on the EKF (which re-identities its covariance), builds
  // a fresh IMUInitializer and a fresh LidarProcessor -- new IVoxMap -- and
  // puts the status back to IMU_INIT.
  m_kf = std::make_shared<PointEKF>();
  m_builder = std::make_shared<MapBuilder>(m_builder_config, m_kf);

  m_last_odom_time = 0.0;
  // The old run's scans say nothing about the new one, and until it reaches
  // MAPPING an empty window is the re-init, not a lost lidar.
  m_health = HealthWindow();
  m_health_seen_mapping = false;
  m_health_idle_warned = false;

  response->success = true;
  response->message = "LIO reset; re-initialising IMU (robot must be still).";
  RCLCPP_WARN(this->get_logger(), "[PointLIONode][resetCB] %s", response->message.c_str());
}

std::string PointLIONode::sourceName(std::size_t i) const
{
  const auto range = m_scan_merger->sourceRange(i);
  return m_node_config.lidar_source_field + " " + std::to_string(range.first) + "-" +
         std::to_string(range.second - 1);
}

}  // namespace syncai_pointlio
