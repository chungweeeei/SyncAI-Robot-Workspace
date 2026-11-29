#ifndef SYNCAI_LOCALIZER__LOCALIZER_NODE_HPP_
#define SYNCAI_LOCALIZER__LOCALIZER_NODE_HPP_

// The ROS shell around the two-stage GICP relocalizer. The registration
// itself lives in localizers/ (icp_localizer.*, small_gicp's RegistrationPCL
// under a rough + refine schedule); this class owns the cloud/odom sync, the
// timer that re-registers and rebroadcasts map -> local_frame, the motion
// gate, and the four ways a guess reaches it (relocalize, initialpose, the
// INI's [initial_pose], and auto_localize's global search -- the one that
// needs no pose from anyone; localizers/global_localizer.* does the search).
// reset_odometry (2026-10) is the fifth, and the only one that also changes
// the odometry under it: it zeroes Point-LIO and carries the map pose across.
//
// Ported into the workspace from SyncAI-Fast-LIO2's `localizer` package in
// 2026-09, the last node in that fork, with the ROS surface unchanged: node
// name `localizer_node`, namespace /<robot_id> (set by the launch), services
// `relocalize` / `relocalize_check`, topics `initialpose` (in) and `map_cloud`
// (out, latched), TF map -> local_frame where local_frame is adopted from the
// first odom message. The service types were already syncai_common's.
//
// THE NAMESPACE IS /<robot_id>, NOT /<robot_id>/localizer. Every doc used to
// say the latter (the fork's own README, the workspace CLAUDE.md, the srv
// comments in SyncAI-Robot-Interface, the rviz config) because the launch
// once set it, but fork commit 3f5f01b (2026-07-29) dropped the `/localizer`
// segment, and the backend has been calling the bare `relocalize` /
// `relocalize_check` and publishing the bare `initialpose` in the robot's
// namespace ever since -- its map gateway records that writing
// `localizer/relocalize` cost it a stack_not_ready refusal against a healthy
// stack. So the resolved names are /<robot_id>/relocalize,
// /<robot_id>/relocalize_check, /<robot_id>/initialpose, /<robot_id>/map_cloud
// and the node is /<robot_id>/localizer_node. auto_localize (2026-10, the
// kidnap recovery) followed the same rule: /<robot_id>/auto_localize, and so
// did reset_odometry: /<robot_id>/reset_odometry. The port keeps that, because
// moving the namespace is a cross-repository change the backend would have
// to follow; the docs were corrected instead.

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

struct NodeConfig
{
  // Absolute names into pointlio's namespace, set as parameters rather than
  // remapped: they are the contract with syncai_pointlio/launch/pointlio.launch.py
  // and the launch here overrides both with the robot_id prefix. The values
  // below are only the fallback for running the node bare.
  std::string cloud_topic = "/pointlio/body_cloud";
  std::string odom_topic = "/pointlio/lio_odom";
  std::string map_frame = "map";
  // Same value as the YAML since 2026-10 (it said "lidar" here and
  // "pointlio_odom" there): the 10 ms timer broadcasts map -> local_frame
  // before the first odom message replaces it with that message's frame_id,
  // and a bare run with no params file used to put an unprefixed "lidar" on
  // TF for that window.
  std::string local_frame = "pointlio_odom";
  // The [map] pcd from system.ini, passed in by the launch file as a parameter override.
  // initialpose uses it to loadMap automatically when no map is loaded yet (the localizer was
  // restarted and no relocalize has run since); an empty string means it is not set, in which
  // case initialpose can only be used after a relocalize.
  std::string map_path = "";
  // The [initial_pose] from system.ini: the robot's known start pose at boot (map frame). When
  // set, it is applied once as the ICP initial guess as soon as the first odom arrives, which is
  // equivalent to an automatic relocalize with no manual service call.
  // Only x / y / yaw: z / roll / pitch are always taken from the current estimate, for the
  // reasons given at applyPlanarGuess -- except when the launch filled it in from the last
  // pose file (last_pose_store.h), which knows the storey: then initial_pose_ground_z is the
  // ground under the robot and use_ground_z is true, exactly as an initialpose with a marked
  // z. The INI's [initial_pose] never sets it.
  bool set_initial_pose = false;
  double initial_pose_x = 0.0;
  double initial_pose_y = 0.0;
  double initial_pose_yaw = 0.0;
  bool initial_pose_use_ground_z = false;
  double initial_pose_ground_z = 0.0;
  // The last pose file (localizers/last_pose_store.h): every trusted registration is a
  // candidate, written at most every last_pose_save_interval seconds and only once the robot
  // has moved last_pose_min_move metres or turned last_pose_min_rot radians since the last
  // write, so a parked robot does not rewrite the eMMC every few seconds. "" = off; the launch
  // sets it to <workspace>/config/state/<robot_id>/last_pose.json.
  std::string last_pose_file = "";
  double last_pose_save_interval = 5.0;
  double last_pose_min_move = 0.05;
  double last_pose_min_rot = 0.035;
  // ... and only while the health log reads OK, and not within this many seconds of the last
  // round it judged LOST (2026-11-04). A trusted round is only a round whose odometry moved
  // slower than max_lio_speed (3 m/s), and a Point-LIO swinging +-5 m on the dock at under
  // 1 m/s passes that: robot01 wrote (-8.69, -4.52) for a dock at (-9.85, -4.55) mid-
  // divergence on 2026-11-04 (14:54:25, 33 s after LOST at 14:53:52), and 0.3 m off on
  // 2026-11-03 (04:54:46, 59 s after LOST). Both LOSTs came from Point-LIO's speed, and a
  // diverging Point-LIO goes on oscillating between them, so the hold outlasts the gaps:
  // the file keeps the last pose from before, which is where the robot was before it went
  // wrong. A reset_odometry does not clear the hold; it only delays the next write.
  double last_pose_after_lost_sec = 300.0;
  // Height of the lidar (Point-LIO's body frame) above the feet, metres. An initialpose that
  // gives a z gives the ground's height, and this raises it to the body's. The controller's
  // and the planner's `lidar_height` are the same number; keep the three equal.
  double lidar_height = 0.481;
  // Ceiling on re-registration. The YAML's 5.0 (since 2026-08-28; the
  // measurements are there) is repeated here since 2026-10 so a missing key
  // degrades to the production value, not to the 1 Hz that produced
  // staircase corrections.
  double update_hz = 5.0;

  // Motion gate. update_hz is a *ceiling* on re-registration, not a schedule:
  // below these thresholds the odom pose has not moved enough to justify a new
  // scan match, so the previous offset is rebroadcast and GICP is skipped
  // entirely. For a parked robot the correct correction is a constant, and
  // re-solving it 5 times a second only resamples GICP's own noise floor
  // (measured on robot01 2026-09-21: 8.9 mm median / 24.9 mm max per update,
  // 193 of 241 updates > 5 mm, while Point-LIO itself moved 0.87 mm/frame).
  double min_update_trans = 0.05;
  double min_update_rot = 0.02;
  // Backstop: re-register this often even when parked, so a slow true drift is
  // still corrected. Kept short on purpose — the failure direction we want is
  // "jitter only partly suppressed", never "frozen on a stale pose".
  double max_update_interval = 2.0;
  // EMA weight applied to a backstop refresh (a re-registration that the motion
  // gate would otherwise have skipped). Motion-triggered updates always use 1.0,
  // so driving is bit-for-bit unchanged and picks up no lag. 1.0 here disables
  // blending and leaves only the gate.
  double static_blend_alpha = 0.1;
  // After a relocalize / initial-pose guess, register at full rate and full
  // alpha for this long. A relocalize returning success is a receipt, not a
  // result: the pose converges over the following rounds. Gating right after
  // the first successful align would leave a parked robot refining at one
  // alpha=0.1 step per max_update_interval, i.e. tens of seconds to converge.
  double post_reloc_settle = 3.0;

  // Source window of the tracking loop (2026-10): the newest this many
  // synchronised body clouds, composed through their odom poses into the
  // newest scan's body frame and registered as one cloud (the same
  // accumulation auto_localize has always done over accum_scans, only
  // shorter). A single filter_num-6 MID360 scan is ~3k points on a
  // non-repetitive pattern -- sparse enough that the rough stage dithers and a
  // parked robot's solution resamples GICP's noise floor every round (the
  // motion gate above exists for that). Three scans is ~0.3 s; Point-LIO's
  // drift over that is well under a centimetre and each scan is already
  // de-skewed to its end. 1 is the single-scan behaviour this node had until
  // 2026-10. The cost is in the refine stage's source size; the `refine:` log
  // line carries the round's ms.
  int track_accum_scans = 3;
  // Refine-stage inlier ratio (inliers / voxelised source points) below which
  // a converged round is dropped anyway. 0 disables it, and it ships disabled:
  // the ratio is logged on every round (`loc: ... inl=`) and the value is to
  // be set from data of a site this was NOT mapped from, the same rule the
  // fitness thresholds follow (params/localizer_params.yaml).
  std::optional<double> min_inlier_ratio;  // <= 0 in the params (the default): nullopt, off
  // A guess from relocalize / initialpose / the INI's [initial_pose] that the
  // timer has not converged on within this long is withdrawn, and the timer
  // goes back to its previous offset + odometry. Until 2026-10 such a guess
  // was retried every round forever, with the TF frozen on the old offset
  // meanwhile (a flat guess on the tilted mount is the classic case, see
  // applyPlanarGuess); only auto_localize / reset_odometry withdrew theirs.
  // Those two still own their guesses and their own deadlines
  // (handOverAndAwait), this timeout does not touch them. <= 0 keeps the old
  // behaviour.
  std::optional<double> guess_timeout_sec{10.0};  // <= 0 in the params: nullopt, off
  // Back-off while lost (2026-10-28). A round whose align() does not converge
  // leaves last_reg where it was, so the motion gate never holds a lost
  // robot back: the timer retries at update_hz for as long as it stays lost,
  // and every one of those rounds runs the rough stage to its iteration cap.
  // On robot01 on 2026-10-28 that was ~1.2 cores for 750+ rounds on a CPU
  // already ~90 % busy, and Point-LIO, which began falling behind ~30 s after
  // the localizer lost track, never caught up (syncai_pointlio's
  // max_lidar_backlog has that half). After lost_backoff_after_rounds
  // consecutive rounds that did not converge, a round with no guess pending
  // and outside a settle window runs at most every lost_backoff_interval
  // seconds, until one converges. A pending guess (relocalize, initialpose,
  // the INI, auto_localize, reset_odometry) and its settle window always run
  // at update_hz: those are the ways out, and auto_localize / reset_odometry
  // have deadlines. 25 rounds is 5 s at 5 Hz, well past the longest
  // non-converged streak of a robot that was tracking (10 rounds on the dp1f
  // replay, and that with the old rough eps -- see the README's "Gotchas").
  // An interval <= 0 disables it.
  int lost_backoff_after_rounds = 25;
  double lost_backoff_interval = 1.0;
  // The 10 ms timer used to send map -> local_frame on every tick, ~100 Hz on
  // /tf, although the stamp is the last scan's (10 Hz) and the offset moves
  // at most update_hz: nine messages in ten repeated the one before, and
  // every /tf subscriber in the domain (both costmaps, the planner, the
  // controller, lio_bridge, robot_state) paid to deserialise and
  // drop each one (2026-11, CPU load). sendBroadCastTF now skips a transform
  // whose stamp AND offset both equal the last one sent -- the stamp alone is
  // not enough, a round that registers against the scan already broadcast
  // updates the offset under the same stamp -- and resends it anyway after
  // tf_keepalive_sec, so a node that joins while the robot stands with no
  // scans arriving (Point-LIO down or resetting, no map frame otherwise)
  // still receives one; tf2 keeps nothing for a late joiner on /tf. <= 0
  // sends every tick, the old behaviour.
  std::optional<double> tf_keepalive_sec{1.0};  // <= 0 in the params: nullopt, off
  // Per-direction use of a registration result: GICP's correction is taken
  // only along the directions its Hessian says the scan constrained, the rest
  // stays with odometry. localizers/localizability.h has the whole argument;
  // the thresholds are first guesses to be set from the `loc:` log lines.
  LocalizabilityConfig localizability;
  // Jump gate: a registration whose map-frame body pose is further from the
  // last ACCEPTED one than the robot could have moved meanwhile is dropped
  // (the TF coasts on odometry for that round). The reference is the last
  // accepted body pose, deliberately NOT the odometry prediction: when
  // Point-LIO diverges the prediction is garbage while GICP's result is right,
  // and the offset absorbing that jump is exactly what kept the TF correct on
  // robot01 on 2026-10-13 -- a gate against the prediction would have thrown
  // the correct rounds away. What this catches is the other case: the solution
  // landing in a different basin (the west-end corner's two solutions), or a
  // round that converged on the wrong structure. The robot tops out at 0.6
  // m/s; 1.5 leaves room for the gait's lurch and the 0.2 s floor on dt.
  bool jump_gate_enabled = true;
  double max_jump_speed = 1.5;      // m/s
  double max_jump_rot_speed = 1.5;  // rad/s
  // After this many consecutive rejections the next round is accepted
  // regardless: by then it is the reference that is suspect, not the new
  // solution. The gate must never freeze the TF on a wrong basin for good --
  // the failure direction this node has always chosen is "jitter partly
  // suppressed", never "frozen on a stale pose".
  int jump_reject_max_streak = 5;

  // reset_odometry. The service name is relative, so from this node's
  // /<robot_id> namespace it resolves to pointlio's /<robot_id>/pointlio/reset.
  std::string lio_reset_service = "pointlio/reset";
  // How long to wait for pointlio's reset response (it swaps the builder and
  // frees the old local map -- well under a second normally).
  double lio_reset_timeout_sec = 2.0;
  // How long to wait for the first odometry of the new run: pointlio re-runs
  // its static IMU init (imu_init_num samples at 200 Hz) and publishes nothing
  // until it is done.
  double wait_lio_timeout_sec = 10.0;
  // How long the timer gets to register against the seeded pose.
  double converge_timeout_sec = 5.0;
  // A registration only becomes the seed for a later reset_odometry when the
  // odometry it was chained to moved slower than this since the previous one.
  // A diverged Point-LIO reports 10-10^4 m/s (robot01 2026-10-13); the robot
  // tops out at 0.6. Generous on purpose: this only decides what is
  // remembered, never what is broadcast.
  double max_lio_speed = 3.0;

  // The health log (2026-10-30, after robot01's Point-LIO diverged on the
  // dock and the node said so in one throttled line before going quiet). One
  // state for the whole node -- NO_MAP, NO_ODOM, RESETTING, LOCALIZING,
  // UNLOCALIZED, LOST, DEGRADED, OK -- logged on every change with the
  // numbers that decided it, and a `loc health:` summary every
  // health_summary_period seconds, so `grep 'loc health'` reads as the
  // node's timeline. Log only: nothing here changes what is broadcast, and
  // relocalize_check keeps its meaning. Every threshold is a first guess
  // from that incident's localizer log (corrections at walking pace: ~1.2 cm
  // mean, 4-6 cm max overnight; 7.6 cm mean, 35 cm max in the round that
  // diverged).
  //  - health_window: the rounds and LIO speeds the state is judged on.
  //  - health_max_lio_speed: LOST when Point-LIO's own position moves faster
  //    than this between two scans. Checked on every synchronised pair, not
  //    only on accepted rounds as max_lio_speed is, because once the rounds
  //    stop converging that check never runs again. The robot tops out at
  //    0.8 m/s; a diverging Point-LIO reads 1.3-2.4 m/s minutes before it
  //    reads 10^4.
  //  - health_degraded_mean_corr / _max_corr: DEGRADED when the correction
  //    of the window's tracking rounds (GICP's pose against the odometry
  //    prediction, before the localizability projection: the `loc:` line's
  //    first dt) is larger than this on average / at its largest.
  //  - health_degraded_rejects: DEGRADED at this many rounds in the window
  //    that did not converge or were dropped (low inliers, degenerate, jump
  //    gate).
  //  - health_odom_timeout: NO_ODOM when no synchronised pair arrived for
  //    this long (wall clock).
  //  - health_recover_sec: a better state is taken only once it has held
  //    this long; a worse one at once. Without it a window edge flips OK /
  //    DEGRADED every round.
  // health_summary_period <= 0 turns the summary off; transitions are always
  // logged.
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
