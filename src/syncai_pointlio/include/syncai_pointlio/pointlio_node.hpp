#ifndef SYNCAI_POINTLIO__POINTLIO_NODE_HPP_
#define SYNCAI_POINTLIO__POINTLIO_NODE_HPP_

// The ROS shell around Point-LIO. Everything numeric lives in map_builder/
// (point_ekf, imu_initializer, lidar_processor, ivox_map); this class owns the
// subscriptions, the sync of a lidar frame with the IMU samples covering it,
// the publishers / TF broadcaster, and the in-place `reset` service.
//
// Ported into the workspace from SyncAI-Fast-LIO2's `pointlio` package in
// 2026-09 with the ROS surface unchanged: node name `pointlio_node`, namespace
// /<robot_id>/pointlio (set by the launch), topics lio_odom / body_cloud /
// world_cloud (lio_path, an accumulated trajectory nothing subscribed to, was
// dropped on 2026-10-28), service `reset`, TF world_frame -> body_frame. The
// only rename is the service *type*, which moved from that repo's `interface`
// package to syncai_common when server and client stopped sharing a repo.

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "syncai_common/srv/reset_lio.hpp"
#include "syncai_pointlio/map_builder/commons.h"
#include "syncai_pointlio/map_builder/map_builder.h"
#include "syncai_pointlio/scan_merger.hpp"
#include "syncai_pointlio/utils.h"

namespace syncai_pointlio
{

struct NodeConfig
{
  std::string body_frame = "body";
  std::string world_frame = "lidar";
  bool print_time_cost = false;
  // The lidar's message type, and with it the input mode:
  //   0: livox_ros_driver2 CustomMsg (the G23's MID360), per-point time in the
  //      message;
  //   1: sensor_msgs/PointCloud2 -- with lidar_time_field (the M20's merged
  //      cloud) a point stream cut into scans by time, without it (a simulated
  //      scan) a message taken whole at its header stamp.
  int lidar_type = 0;
  // The input topics, parameters since 2026-11-24 (remappings of "lidar" /
  // "imu" until then). The relative defaults are for running the node bare
  // only: pointlio.launch.py sets the Livox's /<robot_id>/livox/{lidar,imu},
  // which carry the robot_id and so cannot be written in a params file, and a
  // robot whose sensors are someone else's sets absolute names in its
  // params/models/<robot_model>.yaml (the M20: the vendor's /LIDAR/POINTS_UDP
  // and /IMU, published with no namespace).
  std::string lidar_topic = "lidar";
  std::string imu_topic = "imu";
  // Per-point time of a PointCloud2 lidar (lidar_type 1). Empty (the
  // default): the cloud carries none, and a message is one moment at its
  // header stamp. Named (the M20's "timestamp", a float64 of absolute
  // seconds): every point is given its own time and the messages go through a
  // ScanMerger, whose header has why such a message cannot be taken whole.
  //
  // `merger` is that merger's own config, the parameters declared straight
  // into it: lidar_merge_holdback (how long a scan waits for a late lidar's
  // points, s, and so how much older the odometry's newest point is),
  // lidar_scan_period (the length of the scans cut from the stream),
  // lidar_merge_end_tolerance (how short of a scan's end the lidars may stop
  // and the scan still count as complete) and lidar_source_bounds /
  // lidar_source_timeout (below). ScanMerger::Config has each one's argument,
  // and check() the values it refuses. None is read without lidar_time_field.
  std::string lidar_time_field = "";
  ScanMerger::Config merger;
  // The lidars of a merged cloud told apart, so that a scan waits only for
  // the one that is late: an integer field of the cloud (the M20's "ring")
  // whose values lidar_source_bounds splits into [b0, b1) [b1, b2) ... (the
  // M20's [0, 96, 192]: front, rear). A lidar whose newest point is
  // lidar_source_timeout behind the newest of all is down: WARNed once and no
  // longer waited for. Empty (the default): one fixed holdback. The bounds
  // are handed to the merger only with a field to read them by (the params
  // file's [0] is a placeholder for an empty list).
  std::string lidar_source_field = "";
  // Scale applied to linear_acceleration, into m/s^2: 9.81 for a Livox IMU,
  // which reports g; 1.0 for one already in m/s^2 (the M20's). The filter's
  // gravity is 9.81 (point_ekf.cpp), and satu_acc is compared against the
  // scaled value. One of the sensor keys: the node does not start without
  // it, so this default is never what runs.
  double imu_acc_scale = 10.0;
  // Decimation of the extra body_cloud_dense output, for mapping only (pgo).
  // The filter and body_cloud keep lidar_filter_num; this one is taken from
  // the same scan in the same pass, so it costs nothing while nobody
  // subscribes. On the G23 2 is the floor: at 1 a MID360 scan is ~20k points,
  // ~320 KB as x/y/z/intensity, over CycloneDDS's default 208 KB receive
  // buffer on lo (see CLAUDE.md, "The live merge is a file"). The M20 runs 1:
  // its relay has already kept one point in four, and it is on Fast DDS.
  // <= 0 or >= lidar_filter_num: body_cloud_dense carries body_cloud's points.
  int dense_filter_num = 2;
  // The scan backlog guard (2026-10-28; the README's "Falling behind" has the
  // day it was needed). timerCB takes one scan per tick and lidar_buffer has
  // no bound, so a node slower than the lidar falls behind for good, and
  // nothing downstream can see it: every stamp is the scan's own. When the
  // buffered scans span more than max_lidar_backlog seconds, syncPackage()
  // skips the oldest, at most max_lidar_skip in a row. A skipped scan loses
  // its points only -- its IMU samples go into the next package -- and never
  // more than that at once: seconds of IMU-only propagation on a walking
  // robot put the next scan on the wrong planes, and a diverged solution is
  // worse than a late one. <= 0 disables the guard (an offline replay that
  // wants every scan).
  double max_lidar_backlog = 0.3;
  int max_lidar_skip = 2;

  // The health log (2026-11-02; the README's "The health log" has the
  // divergence it came from and how to read a line). One `lio health:` line
  // per health_summary_period (<= 0: off), a WARN with every reason that
  // holds when
  //  - the speed exceeded health_max_speed anywhere in the window;
  //  - an IMU sample had an axis at or over satu_acc / satu_gyro (dropped
  //    from the update, PointEKF::updateIMU);
  //  - a scan's lidar update had no effective point at all (IMU only);
  //  - health_min_effective_ratio > 0 and a scan's effective / points fell
  //    under it (0, the default: unchecked until a healthy robot's ratio has
  //    been measured).
  // Log only: nothing here changes the filter or what is published.
  double health_summary_period = 1.0;
  double health_max_speed = 1.5;
  double health_min_effective_ratio = 0.0;
};

// The health log's tally of one summary window (NodeConfig::health_*), from
// MapBuilder::health() after every MAPPING scan. timerCB / resetCB only.
struct HealthWindow
{
  int scans = 0;
  long points = 0;
  long near = 0;
  long effective = 0;
  double residual_sum = 0.0;
  double effective_ratio_min = 1.0;
  int chunks = 0;
  int chunks_updated = 0;
  int scans_without_update = 0;
  int imu_samples = 0;
  int acc_saturated = 0;
  int gyro_saturated = 0;
  double acc_abs_max = 0.0;
  double gyro_abs_max = 0.0;
  double speed_max = 0.0;
  double cost_ms_sum = 0.0;
  double cost_ms_max = 0.0;
};

// One lidar scan waiting for the filter, whichever input it came from: its
// start time, the filter's cloud (each point's curvature its offset from that
// start, ms) and the dense one -- the filter's cloud itself when the dense
// output is off. The scan merger's own output type, so its scans go into the
// buffer as they are.
using LidarScan = ScanMerger::Scan;

struct StateData
{
  bool lidar_pushed = false;

  std::mutex imu_mutex;
  std::mutex lidar_mutex;

  double last_lidar_time = -1.0;
  double last_imu_time = -1.0;

  std::deque<IMUData> imu_buffer;
  // Never holds a scan with no point: syncPackage reads a scan's last point
  // for its end time (enqueueScan's callers see to it).
  std::deque<LidarScan> lidar_buffer;
};

class PointLIONode : public rclcpp::Node
{
public:
  PointLIONode();

  // Declares every parameter, read-only, and stops the node on a value it
  // cannot run on. See the definition for the rules and why these are ROS
  // parameters and not a hand-parsed YAML.
  void loadParameters();
  // loadParameters' two refusals, both by std::invalid_argument, which main()
  // turns into one FATAL line and exit code 1: the robot's sensor parameters
  // left unset (they have no default), and every value with no meaning.
  void requireSensorKeys();
  void validateConfig() const;

  // Subscription callbacks: buffer only, no processing. They run in
  // m_sensor_group, concurrently with timerCB / resetCB, so every touch of
  // StateData's buffers holds that buffer's mutex.
  void imuCB(const sensor_msgs::msg::Imu::SharedPtr msg);
  void lidarCB(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg);
  void pc2CB(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  // What both converters are told to keep of a message (utils.h): the
  // filter's decimation, the dense output's, the range.
  DecimateOptions decimateOptions() const;

  // The one way into lidar_buffer, for all three inputs (a Livox message, a
  // PointCloud2 taken whole, a scan the merger cut). The caller holds
  // lidar_mutex and passes a scan with at least one point. A start time
  // before the last one's is a stream that started over (a bag played again,
  // a driver restart): what is still buffered is the old stream's and goes.
  void enqueueScan(LidarScan scan);
  // pc2CB's two inputs. A cloud with per-point time is a piece of the point
  // stream, which the merger cuts into scans; one without is a scan by
  // itself, one moment at its header stamp.
  void ingestStream(const ConvertedCloud & in);
  void ingestWhole(double stamp, const CloudType::Ptr & cloud, const CloudType::Ptr & dense);
  // A message none of whose points was kept: said (throttled) and not
  // buffered. The filter then stands at the last scan until one with points
  // comes -- what a lidar that sends nothing already does -- and lio_odom
  // stops, which is what stops the robot (the costmaps' cloud goes stale).
  void warnEmptyScan(std::size_t raw_points);

  // Assembles m_package from one lidar frame plus the IMU samples that cover
  // it; false while the IMU has not caught up to the end of the scan.
  bool syncPackage();

  // Skipped while nobody subscribes: the conversion is the cost.
  void publishCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub,
    const CloudType & cloud, const std::string & frame_id, double time);
  // x / y / z / intensity only, 16 B a point: pcl::toROSMsg would write the
  // whole PointXYZINormal (48 B), three times the bytes for fields pgo drops.
  void publishCompactCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub,
    const CloudType & cloud, const std::string & frame_id, double time);
  // lio_odom and the TF, world_frame -> body_frame, of the filter's state now
  void publishOdometry(double time);
  void broadCastTF(double time);

  // 20 ms wall timer: sync, process, publish.
  void timerCB();
  // The backlog guard's report, every few seconds from timerCB: a WARN while
  // scans are being skipped, an INFO once they no longer are.
  void reportBacklog();
  // The health log (NodeConfig::health_*): one MAPPING scan into the window,
  // and the `lio health:` line once the window is over, every timerCB tick.
  void recordHealth(double cost_ms);
  void reportHealth();
  // The publish half of timerCB, once the builder is MAPPING: TF, odometry,
  // the deskewed clouds, all for m_package.
  void publishResults();
  // "ring 96-191": a scan-merger source as the logs name it
  std::string sourceName(std::size_t i) const;

  // The `reset` service: throw the whole solution away and start over, in
  // place. Takes no lock against timerCB: it relies on sharing the default
  // callback group with it (see the definition's comment).
  void resetCB(
    const std::shared_ptr<syncai_common::srv::ResetLIO::Request> request,
    std::shared_ptr<syncai_common::srv::ResetLIO::Response> response);

private:
  // One parameter, declared read-only: every one is read in loadParameters()
  // and never again, so a set while running could only be accepted and
  // ignored. Overrides from the params files and the launch still apply --
  // they are what is read.
  template <typename T>
  T declare(const std::string & name, const T & default_value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return this->declare_parameter<T>(name, default_value, descriptor);
  }

  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr m_lidar_sub;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_pc2_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_imu_sub;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_world_cloud_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_dense_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;

  // The lidar / IMU subscriptions only; timer and reset stay in the default
  // group. See the constructor.
  rclcpp::CallbackGroup::SharedPtr m_sensor_group;
  rclcpp::TimerBase::SharedPtr m_timer;
  rclcpp::Service<syncai_common::srv::ResetLIO>::SharedPtr m_reset_srv;
  // Stamp of the last odometry sample this node published, in the lidar's clock
  // (the same value that goes into lio_odom's and body_cloud's headers). Kept
  // only so resetCB can hand it to pgo as the boundary between the two runs;
  // 0.0 until MAPPING is first reached, and again after every reset.
  double m_last_odom_time = 0.0;
  // The backlog guard's bookkeeping (NodeConfig::max_lidar_backlog), touched
  // only from timerCB (syncPackage runs inside it): scans skipped and the
  // widest backlog seen since the last report, when that report went out, and
  // whether it was a WARN still waiting for its all-clear.
  int m_backlog_skipped = 0;
  double m_backlog_max_seen = 0.0;
  // Cuts a PointCloud2 lidar with per-point time into scans
  // (NodeConfig::lidar_time_field); null without one. Guarded by
  // m_state_data.lidar_mutex, as the buffers it fills are: pc2CB feeds it,
  // resetCB empties it, reportBacklog reads its counts.
  std::unique_ptr<ScanMerger> m_scan_merger;
  // Whether the "no such time field in the cloud" error is out, pc2CB only
  bool m_time_field_missing_logged = false;
  // Whether the "no such source field in the cloud" error is out, pc2CB only
  bool m_source_field_missing_logged = false;
  std::chrono::steady_clock::time_point m_last_backlog_report = std::chrono::steady_clock::now();
  bool m_backlog_warned = false;
  // The health log's window, when it started, whether a scan has been
  // processed in MAPPING since start / the last reset (the no-scan WARN means
  // nothing before that), and whether that WARN is out. timerCB / resetCB
  // only.
  HealthWindow m_health;
  std::chrono::steady_clock::time_point m_last_health_report = std::chrono::steady_clock::now();
  bool m_health_seen_mapping = false;
  bool m_health_idle_warned = false;
  StateData m_state_data;
  SyncPackage m_package;
  NodeConfig m_node_config;
  Config m_builder_config;
  // t_il / r_il as declared, for validateConfig() to judge their lengths
  std::vector<double> m_t_il_param;
  std::vector<double> m_r_il_param;
  // The filter's state is shared with the builder (and its two processors);
  // the builder and the broadcaster are the node's alone.
  std::shared_ptr<PointEKF> m_kf;
  std::unique_ptr<MapBuilder> m_builder;
  std::unique_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
};

}  // namespace syncai_pointlio

#endif  // SYNCAI_POINTLIO__POINTLIO_NODE_HPP_
