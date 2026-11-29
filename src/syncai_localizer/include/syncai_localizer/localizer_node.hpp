#ifndef SYNCAI_LOCALIZER__LOCALIZER_NODE_HPP_
#define SYNCAI_LOCALIZER__LOCALIZER_NODE_HPP_

// The ROS shell around the two-stage GICP relocalizer: the cloud + odom sync,
// the timer that registers and broadcasts map -> local_frame, and the ways a
// guess arrives (relocalize, initialpose, the boot pose, auto_localize,
// reset_odometry). The registration and every rule the timer applies are in
// localizers/, ROS-free and tested; the README has the design and its history.
//
// The node runs in /<robot_id>, NOT /<robot_id>/localizer: the backend calls
// the bare relocalize / relocalize_check / auto_localize / reset_odometry and
// publishes the bare initialpose there. Moving it is a cross-repository change
// (README, "The namespace is the bare robot_id").

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "syncai_common/msg/localization_status.hpp"
#include "syncai_common/srv/auto_localize.hpp"
#include "syncai_common/srv/is_valid.hpp"
#include "syncai_common/srv/relocalize.hpp"
#include "syncai_common/srv/reset_lio.hpp"
#include "syncai_common/srv/reset_odometry.hpp"
#include "syncai_localizer/localizers/commons.h"
#include "syncai_localizer/localizers/estimate_state.h"
#include "syncai_localizer/localizers/global_localizer.h"
#include "syncai_localizer/localizers/guarded.h"
#include "syncai_localizer/localizers/health_judge.h"
#include "syncai_localizer/localizers/icp_localizer.h"
#include "syncai_localizer/localizers/last_pose_store.h"
#include "syncai_localizer/localizers/localizability.h"
#include "syncai_localizer/localizers/pose3.h"
#include "syncai_localizer/localizers/round_gates.h"

namespace syncai_localizer
{

// Every parameter, declared with these values as its defaults (loadParameters): a key missing
// from the params file keeps the value here, so each repeats the production value. The README's
// "Parameters" table has each one, and its sections the measurements behind it.
struct NodeConfig
{
  // Absolute names in pointlio's namespace, which a relative name from /<robot_id> cannot
  // reach: the launch sets them to /<robot_id>/pointlio/..., the contract with
  // pointlio.launch.py. These values are only for running the node bare.
  std::string cloud_topic = "/pointlio/body_cloud";
  std::string odom_topic = "/pointlio/lio_odom";
  std::string map_frame = "map";
  // Replaced by the first odom message's frame_id; broadcast until then, so the launch sets it
  // to the same <robot_id>/pointlio_odom.
  std::string local_frame = "pointlio_odom";
  // The [map] pcd from the INI, or "" for no map (the node then broadcasts the identity
  // offset and waits for relocalize).
  std::string map_path = "";

  // The boot guess: the last pose file when it is for this map, else the INI's
  // [initial_pose]. x / y / yaw only, roll / pitch from the current estimate (see
  // applyPlanarGuess); a z only from the file, which knows the storey.
  bool set_initial_pose = false;
  double initial_pose_x = 0.0;
  double initial_pose_y = 0.0;
  double initial_pose_yaw = 0.0;
  bool initial_pose_use_ground_z = false;
  double initial_pose_ground_z = 0.0;

  // The last pose file (localizers/last_pose_store.h; "" = off): written at most every
  // save_interval, only after min_move / min_rot of motion, only while the health log reads
  // OK and not within after_lost_sec of a LOST -- a diverging Point-LIO passes the speed test
  // alone and once wrote a pose a metre off (README, "The last pose file").
  std::string last_pose_file = "";
  double last_pose_save_interval = 5.0;
  double last_pose_min_move = 0.05;
  double last_pose_min_rot = 0.035;
  double last_pose_after_lost_sec = 300.0;

  // Lidar (Point-LIO's body) above the feet, m: a ground z plus this is the body's. The
  // controller's and the planner's lidar_height are the same number; keep the three equal.
  double lidar_height = 0.481;
  // A ceiling on registration, not a schedule. 1 Hz gave staircase corrections, and a round
  // (30-50 ms) must fit in the period with Point-LIO on the same CPU.
  double update_hz = 5.0;

  // The motion gate (README, "The motion gate"): below these the offset is rebroadcast and
  // GICP skipped; max_update_interval re-registers a parked robot anyway, blended in at
  // static_blend_alpha (1.0 = no blend). The failure direction must stay "jitter partly
  // suppressed", never "frozen on a stale pose".
  double min_update_trans = 0.05;
  double min_update_rot = 0.02;
  double max_update_interval = 2.0;
  double static_blend_alpha = 0.1;
  // Full rate and full weight this long after a guess: a relocalize's pose converges over the
  // rounds that follow, and the gate would stretch that to tens of seconds.
  double post_reloc_settle = 3.0;

  // Scans composed into one source cloud per round (README, "The source window"). Its cost is
  // in the refine stage; the `refine:` log line has the round's ms. 1 = a single scan.
  int track_accum_scans = 3;
  // Refine inlier ratio below which a converged round is dropped. Off until set from a site
  // the map was not made from; every round logs it (`loc: ... inl=`).
  std::optional<double> min_inlier_ratio;  // <= 0 in the params (the default): nullopt, off
  // A guess from relocalize / initialpose / the boot pose not converged on within this is
  // withdrawn; auto_localize and reset_odometry own theirs (README, "Guess timeout").
  std::optional<double> guess_timeout_sec{10.0};  // <= 0 in the params: nullopt, off
  // After this many rounds in a row that did not converge, a tracking round runs only every
  // interval: each such round runs the rough stage to its cap on Point-LIO's CPU (README,
  // "Back-off while lost"). A guess always runs at update_hz.
  int lost_backoff_after_rounds = 25;
  double lost_backoff_interval = 1.0;
  // An unchanged stamp + offset is not sent again on /tf until this has passed: every /tf
  // subscriber in the domain pays for each message, and tf2 keeps nothing for a late joiner.
  std::optional<double> tf_keepalive_sec{1.0};  // <= 0 in the params: nullopt, off
  // Which directions a round may correct (localizers/localizability.h).
  LocalizabilityConfig localizability;
  // The jump gate (localizers/round_gates.h, README "The jump gate"). Against the last
  // accepted pose, never the odometry prediction, which is garbage when Point-LIO diverges.
  bool jump_gate_enabled = true;
  double max_jump_speed = 1.5;      // m/s
  double max_jump_rot_speed = 1.5;  // rad/s
  int jump_reject_max_streak = 5;

  // reset_odometry (README, "reset_odometry"). The service name is relative, so it resolves
  // to /<robot_id>/pointlio/reset.
  std::string lio_reset_service = "pointlio/reset";
  double lio_reset_timeout_sec = 2.0;
  // Point-LIO re-runs its static IMU init and publishes nothing until it is done.
  double wait_lio_timeout_sec = 10.0;
  double converge_timeout_sec = 5.0;
  // A registration seeds a later reset_odometry only when its odometry moved slower than
  // this. It decides what is remembered, never what is broadcast; health_max_lio_speed is the
  // stricter test the last pose file adds (README, "reset_odometry").
  double max_lio_speed = 3.0;

  // The health log (localizers/health_judge.h, README "The health log"). Log only: nothing
  // here changes what is broadcast. Every threshold is a first guess from one incident.
  std::optional<double> health_summary_period{10.0};  // <= 0 in the params: nullopt, off
  double health_window = 10.0;
  double health_max_lio_speed = 1.5;
  double health_degraded_mean_corr = 0.04;
  double health_degraded_max_corr = 0.20;
  int health_degraded_rejects = 2;
  double health_odom_timeout = 1.0;
  double health_recover_sec = 5.0;

  // The same values as the rules in localizers/ take them.
  MotionGateConfig motionGateConfig() const
  {
    return {min_update_trans, min_update_rot, max_update_interval, static_blend_alpha};
  }
  LostBackoffConfig lostBackoffConfig() const
  {
    return {lost_backoff_after_rounds, lost_backoff_interval};
  }
  JumpGateConfig jumpGateConfig() const
  {
    return {jump_gate_enabled, max_jump_speed, max_jump_rot_speed, jump_reject_max_streak};
  }
  HealthConfig healthConfig() const
  {
    HealthConfig cfg;
    cfg.window = health_window;
    cfg.max_lio_speed = health_max_lio_speed;
    cfg.degraded_mean_corr = health_degraded_mean_corr;
    cfg.degraded_max_corr = health_degraded_max_corr;
    cfg.degraded_rejects = health_degraded_rejects;
    cfg.odom_timeout = health_odom_timeout;
    cfg.recover_sec = health_recover_sec;
    cfg.lost_after_rounds = lost_backoff_after_rounds;
    return cfg;
  }
};

// One synchronised body cloud with the odom pose it was taken at, for
// auto_localize's accumulation.
struct ScanRecord
{
  CloudType::Ptr cloud;
  Pose3 odom;  // localmap_T_body
};

// What one tick of the timer registers from, taken before it decides whether to.
struct RoundInput
{
  rclcpp::Time now{0, 0, RCL_SYSTEM_TIME};
  // The loaded map's name at the snapshot: a relocalize that switched maps since makes the
  // round's pose one on the previous map, and the last pose file is not written from it.
  std::string map;
  RoundKind kind = RoundKind::kTracking;
  // The pending guess (kGuess), or offset x odometry (map_T_body either way).
  M4F start = M4F::Identity();
  // The newest scan's odometry pose and stamp, and the reset_epoch they were read under.
  Pose3 odom;
  builtin_interfaces::msg::Time stamp;
  uint64_t reset_epoch = 0;
  // The newest track_accum_scans records, the newest last.
  std::vector<ScanRecord> window;
};

// GICP's pose against the odometry prediction, before the localizability projection (m / rad):
// the `loc:` line's first dt / dr, and what the health log's corrections are.
struct RoundCorrection
{
  double translation = 0.0;
  double rotation = 0.0;
};

// What runRound found. commitRound applies it.
struct RoundReport
{
  RoundOutcome outcome = RoundOutcome::kNotConverged;
  // kAccepted: map_T_body of the newest scan, after the localizability projection.
  Pose3 map_body;
  // The projection changed the correction (counted whatever the gates after it decided).
  bool projected = false;
  // A tracking round with a previous registration to predict from; none on a guess or settle
  // round, whose correction is a discontinuity by design.
  std::optional<RoundCorrection> correction;
  // The refine stage's, from align(): valid once it converged.
  double inlier_ratio = 0.0;
  double fitness = 0.0;
  // The round read skip_speed_check: it straddles reset_odometry's jump, and the speed checks
  // do not apply to it.
  bool skip_speed = false;
  // This scan's stamp minus the last accepted round's.
  double scan_dt = 0.0;
};

// What syncCB writes and the timer and the services read: the newest synchronised scan and
// what is derived from it, and the offset broadcast against it. All of it is reached through
// NodeState::intake's lock.
struct Intake
{
  // A cloud + odom pair has arrived (and local_frame was adopted from it).
  bool message_received = false;
  builtin_interfaces::msg::Time last_message_time;
  CloudType::Ptr last_cloud = std::make_shared<CloudType>();
  Pose3 last_odom;    // localmap_T_body
  Pose3 last_offset;  // map_T_localmap: written by an accepted round and by reset_odometry's seed
  // The last GlobalLocConfig::accum_scans synchronised clouds, newest at the back. Each is its
  // own allocation, so a snapshot of the pointers stays valid while syncCB keeps going.
  std::deque<ScanRecord> recent_scans;

  // The health log's measure of Point-LIO: its speed between consecutive pairs (wall seconds,
  // m/s), the pair those speeds are measured from (cleared at reset_odometry's boundary, where
  // the odometry jumps to the origin by design), and when the last pair arrived (NO_ODOM).
  std::deque<std::pair<double, double>> lio_speeds;
  struct OdomSample
  {
    V3D t = V3D::Zero();
    double stamp = 0.0;
  };
  std::optional<OdomSample> prev_odom;
  double last_pair_wall = 0.0;

  // reset_odometry's gate on the input.
  //  - intake_paused: syncCB drops everything -- the old run's tail is still in flight when
  //    the reset lands.
  //  - lio_boundary: afterwards, syncCB drops every pair stamped at or before ResetLIO's
  //    last_odom_time, the same gate pgo_node uses. None until the first reset.
  //  - scan_seq: pairs accepted so far, so the service can wait for the new run's first.
  //  - reset_epoch: bumped when a reset starts; a timer round that snapshotted an older epoch
  //    drops its result instead of writing an old-run offset over the new run's seed.
  bool intake_paused = false;
  std::optional<double> lio_boundary;
  uint64_t scan_seq = 0;
  uint64_t reset_epoch = 0;
};

struct NodeState
{
  Guarded<Intake> intake;
  // The trusted pose below: written by the timer, read by reset_odometry.
  std::mutex service_mutex;

  // The start pose from config has not been applied yet. Only the timer thread touches it (set
  // during construction, then read and written only in timerCB once spin has started), so it
  // needs no lock.
  bool initial_pose_pending = false;
  rclcpp::Time last_send_tf_time = rclcpp::Clock().now();
  // What sendBroadCastTF last put on /tf, and when (timer thread only:
  // every caller is in timerCB), for NodeConfig::tf_keepalive_sec.
  struct SentTransform
  {
    builtin_interfaces::msg::Time stamp;
    Pose3 offset;
    std::chrono::steady_clock::time_point time;
  };
  std::optional<SentTransform> tf_sent;
  // The PCD the localizer currently registers against, set on every
  // successful loadMap; auto_localize reads poses.txt beside it. Only written
  // during construction and on the services' callback group, and only read on
  // that group, so it needs no lock.
  std::string loaded_map_path;
  // What localization_status last carried (timer thread only: publishStatusIfChanged is its
  // one writer and reader), so that it is published on a change and not at the timer's rate.
  struct SentStatus
  {
    std::string map;
    bool converged = false;
    std::uint64_t epoch = 0;
  };
  std::optional<SentStatus> status_sent;
  // The last pose file's throttle (timer thread only): what was written last, and when.
  struct SavedPose
  {
    V3D t = V3D::Zero();
    double yaw = 0.0;
    rclcpp::Time time{0, 0, RCL_SYSTEM_TIME};
  };
  std::optional<SavedPose> last_pose_saved;
  // When updateHealth last judged a round LOST (wall seconds, its clock), before the recover
  // hysteresis, for NodeConfig::last_pose_after_lost_sec. Timer thread only.
  std::optional<double> health_last_lost;

  // The last *accepted* registration (timer thread only): what the next round's
  // gates measure against. None before the first, when no gate applies.
  struct Registration
  {
    // Odometry pose of its scan: the motion gate's reference.
    Pose3 odom;
    // Map-frame body pose (the projected solution, before any backstop blend): the jump
    // gate's reference.
    Pose3 map_body;
    rclcpp::Time time{0, 0, RCL_SYSTEM_TIME};
    // Stamp (seconds) of its scan. The speed checks divide a distance between two scans'
    // poses by this, never by `time`: the timer's 0.2 s and the scans' spacing are not the
    // same interval.
    double stamp = 0.0;
  };
  std::optional<Registration> last_reg;
  // Full-rate window after a relocalize; see NodeConfig::post_reloc_settle.
  rclcpp::Time settle_until{0, 0, RCL_SYSTEM_TIME};
  int jump_reject_streak = 0;

  // guess_timeout_sec's clock (timer thread only).
  GuessTimer guess_timer;
  // lost_backoff bookkeeping (timer thread only): consecutive rounds whose
  // align() did not converge, and when the last of them ran. A converged
  // align() clears the streak, whatever the gates after it decide.
  int not_converged_streak = 0;
  rclcpp::Time last_not_converged_time{0, 0, RCL_SYSTEM_TIME};

  // Round counters (timer thread only), summarised in one `loc stats:` log
  // line a minute so a replay's acceptance rate can be read off the log
  // without counting `refine:` lines. "run" is rounds that reached align();
  // gate-skipped ticks are not rounds.
  std::array<uint64_t, kRoundOutcomes> rounds_by_outcome{};
  uint64_t rounds_projected = 0;
  rclcpp::Time last_stats_log{0, 0, RCL_SYSTEM_TIME};

  // The health log (NodeConfig::health_*), timer thread only.
  //  - health_rounds: the window's rounds, oldest first.
  //  - health: the state logged last, since when and why, with the better
  //    state waiting out health_recover_sec.
  std::deque<HealthRound> health_rounds;
  HealthHysteresis health;
  double last_health_eval = 0.0;
  double last_health_summary = 0.0;

  // The last TRUSTED registration, map_T_body: one that converged while the
  // odometry moved plausibly (NodeConfig::max_lio_speed). reset_odometry's
  // default seed. Written by the timer, read by the service (service_mutex).
  std::optional<Pose3> good_map_body;

  // reset_odometry's hold on the pipeline while Point-LIO restarts (Intake has the rest).
  //  - lio_resetting: the timer only rebroadcasts the TF, no registration,
  //    no write to last_offset (which the service writes meanwhile).
  //  - skip_speed_check: the next registration straddles the odometry jump;
  //    measuring LIO speed across it would read the jump as divergence.
  std::atomic<bool> lio_resetting{false};
  std::atomic<bool> skip_speed_check{false};
};

// What globalSearch() hands back: the search result, the pose it found at the
// reference scan, and that pose re-applied to the newest odometry -- the
// guess to give the timer.
struct GlobalSearchOutcome
{
  GlobalLocResult found;
  Pose3 map_body;
  M4F guess = M4F::Identity();
};

enum class Convergence { kConverged, kSuperseded, kTimedOut };

// How searchAndConverge ended: the timer's Convergence, or the search itself found nothing.
enum class SearchResult { kConverged, kNotFound, kSuperseded, kTimedOut };

class LocalizerNode : public rclcpp::Node
{
public:
  LocalizerNode();

private:
  // Declares every parameter with the struct default as its default. See the
  // definition for why these are ROS parameters and not a hand-parsed YAML.
  void loadParameters();

  // loadMap() of map_path during construction, so relocalize / initialpose
  // only ever have to deal with the guess. See the definition.
  void loadInitialMap();

  // 10 ms wall timer: apply a pending guess, rebroadcast the last offset, and
  // re-register at most update_hz (motion-gated).
  void timerCB();

  // ApproximateTime-synchronised body cloud + LIO odom: buffer only.
  void syncCB(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud_msg,
    const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg);

  // Broadcast map -> local_frame with the current offset at `stamp`, or at the newest scan's
  // stamp when none is given, unless it is the transform last sent and tf_keepalive_sec has
  // not passed since. The offset and the stamp are read under one lock.
  void sendBroadCastTF(const std::optional<builtin_interfaces::msg::Time> & stamp = std::nullopt);

  // `relocalize`: (re)load a map and store the request's RAW 6-DOF pose as the
  // next guess. Runs on the services' callback group.
  void relocCB(
    const std::shared_ptr<syncai_common::srv::Relocalize::Request> request,
    std::shared_ptr<syncai_common::srv::Relocalize::Response> response);

  // `initialpose` (rviz "2D Pose Estimate", the console): x / y / yaw through
  // applyPlanarGuess, plus z as a ground height when the message marks it (a
  // positive z variance). Same callback group as the services.
  void initialPoseCB(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  // Build the ICP initial guess from a 2D start pose, keeping the current
  // estimate's roll / pitch, and its z unless `ground_z` names the storey.
  // See the definition for why a flat guess never converges on this robot.
  void applyPlanarGuess(
    double x, double y, double yaw, const char * source,
    std::optional<double> ground_z = std::nullopt);

  // `auto_localize`: hint-free global search, then a wait for the timer to
  // register against the winner. Both halves have a deadline, and a failure in
  // either leaves localization as it was. Same callback group as the services.
  void autoLocCB(
    const std::shared_ptr<syncai_common::srv::AutoLocalize::Request> request,
    std::shared_ptr<syncai_common::srv::AutoLocalize::Response> response);

  // `reset_odometry`: zero Point-LIO (pointlio/reset) and carry the map pose
  // across the jump, then wait for the timer to confirm it -- optionally
  // falling back to auto_localize's search, or (skip_seed, the kidnap case)
  // going straight to it on new-run scans. The robot must be standing still.
  // Same callback group as the services; ResetOdometry.srv is the contract.
  void resetOdomCB(
    const std::shared_ptr<syncai_common::srv::ResetOdometry::Request> request,
    std::shared_ptr<syncai_common::srv::ResetOdometry::Response> response);

  // `relocalize_check`: did the first registration after the last guess succeed?
  void relocCheckCB(
    const std::shared_ptr<syncai_common::srv::IsValid::Request> request,
    std::shared_ptr<syncai_common::srv::IsValid::Response> response);

  void publishMapCloud(const builtin_interfaces::msg::Time & time);
  // The "no map" message on map_cloud, latched at a start with no map (loadInitialMap).
  void publishEmptyMapCloud();

  // Declare `name` with `field` as its default and store the value back in `field`.
  template <typename T>
  void param(const std::string & name, T & field);
  // A parameter that a value <= 0 turns off: nullopt then.
  void param(const std::string & name, std::optional<double> & field);

  // auto_localize's search half, shared with reset_odometry's fallback:
  // accumulate recent_scans, search poses.txt, re-apply the winner to the
  // newest odom. False with `error` set when it could not run or found nothing
  // acceptable; `out.found` is filled whenever the search ran, for diagnosis.
  bool globalSearch(
    GlobalLocalizer::Clock::time_point deadline, GlobalSearchOutcome & out, std::string & error);

  // Hand `guess` (map_T_body) to the timer as a service guess and wait for
  // its converged registration. On timeout the guess is withdrawn and the
  // timer goes back to its offset + odometry. timeout_sec <= 0 waits forever.
  Convergence handOverAndAwait(const M4F & guess, double timeout_sec);

  // globalSearch, then handOverAndAwait on its result with auto_loc.converge_timeout_sec.
  // `before_handover` runs between the two, only when the search found a pose. `out` is
  // filled whenever the search ran; `error` says why on kNotFound.
  SearchResult searchAndConverge(
    GlobalSearchOutcome & out, std::string & error, const std::function<void()> & before_handover);

  // map_T_body at the newest odometry, from the current offset.
  Pose3 currentMapPose();

  // timerCB's steps, in order. The config start pose, applied once on the first odometry.
  void applyBootGuessOnce();
  // The pending guess (withdrawn here when it timed out) or the odometry prediction, with
  // the newest scan and its window.
  RoundInput snapshotRound(const rclcpp::Time & now);
  // The blend weight to register with, or nullopt to rebroadcast the offset and skip the
  // round: no map, lost and backing off, or parked and recently registered.
  std::optional<double> decideRegistration(const RoundInput & in);
  // One registration round: align, the localizability projection and the jump gate. It reads
  // the state and changes none of it, but for taking skip_speed_check.
  RoundReport runRound(const RoundInput & in);
  // The one place a round changes the state: streaks, counters, the health log, and for an
  // accepted round the offset. False when the round was superseded and nothing is to be
  // broadcast.
  bool commitRound(const RoundInput & in, RoundReport report, double alpha);
  // commitRound's accepted case: the offset, the references the next round measures against,
  // the trusted pose, the pending guess, the last pose file. False when a reset_odometry
  // began meanwhile, with nothing written.
  bool acceptRound(const RoundInput & in, const RoundReport & report, double alpha);

  // One `loc stats:` line a minute from the round counters in NodeState.
  void logRoundStats(const rclcpp::Time & now);

  // The health log (NodeConfig::health_*): one round into the window.
  void recordHealthRound(const HealthRound & round);
  // Judge the state from the window, log a change, and the summary when it
  // is due. From timerCB, at most every 0.2 s.
  void updateHealth(double now);

  // Write the last trusted pose to NodeConfig::last_pose_file when the throttle allows.
  // `round_map` is the map name snapshot taken when the round started; a relocalize that
  // switched maps mid-round makes it stale, and nothing is written then.
  void maybeSaveLastPose(const rclcpp::Time & now, const std::string & round_map);

  // Load the map at `pcd_path` and make it the one this node is on: its path and name, a new
  // epoch, and the latched map_cloud. False with `error` set when it did not load, and then
  // nothing changed: the previous map stays.
  bool loadMapAndAnnounce(const std::string & pcd_path, std::string & error);

  // Publish localization_status when the loaded map, relocalize_check's answer or the epoch
  // differs from what was last sent. From timerCB, before its no-odometry return, so a
  // localizer with no map or no odometry yet is heard from too.
  void publishStatusIfChanged();

  NodeConfig m_config;
  NodeState m_state;
  // The loaded map's name, the pending guess, relocalize_check's answer and the epoch
  // localization_status carries: written by the services, read and written by the timer.
  EstimateState m_estimate;

  ICPConfig m_localizer_config;
  std::shared_ptr<ICPLocalizer> m_localizer;
  GlobalLocConfig m_global_config;
  // Only ever used from the services' group (auto_localize, reset_odometry;
  // mutually exclusive), so one search at a time and no lock of its own.
  std::shared_ptr<GlobalLocalizer> m_global_localizer;
  message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
  message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
  rclcpp::TimerBase::SharedPtr m_timer;
  std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>
    m_sync;
  std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
  // The services and initialpose live here, apart from the timer/subscriber
  // group, paired with the 3-thread MultiThreadedExecutor in main.cpp: a
  // multi-second loadMap inside relocCB must not gap the TF rebroadcast.
  rclcpp::CallbackGroup::SharedPtr m_srv_cb_group;
  rclcpp::Service<syncai_common::srv::Relocalize>::SharedPtr m_reloc_srv;
  rclcpp::Service<syncai_common::srv::IsValid>::SharedPtr m_reloc_check_srv;
  rclcpp::Service<syncai_common::srv::AutoLocalize>::SharedPtr m_auto_loc_srv;
  rclcpp::Service<syncai_common::srv::ResetOdometry>::SharedPtr m_reset_odom_srv;
  // reset_odometry blocks on this client's future, so its response must be
  // delivered on a different executor thread -- a group of its own, and the
  // third thread in main.cpp. Same arrangement as pgo_node's ResetLIO client.
  rclcpp::CallbackGroup::SharedPtr m_cli_cb_group;
  rclcpp::Client<syncai_common::srv::ResetLIO>::SharedPtr m_lio_reset_cli;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr m_initialpose_sub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_map_cloud_pub;
  // Latched facts for syncai_robot_state, which owns the robot's state machine; see
  // publishStatusIfChanged and EstimateState::Snapshot::epoch.
  rclcpp::Publisher<syncai_common::msg::LocalizationStatus>::SharedPtr m_status_pub;
};

}  // namespace syncai_localizer

#endif  // SYNCAI_LOCALIZER__LOCALIZER_NODE_HPP_
