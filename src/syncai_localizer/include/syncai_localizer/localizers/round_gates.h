#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cstddef>
#include <optional>

// The rules that decide whether the timer registers a round and whether it
// keeps the result, as functions of numbers: no ROS, no clock of their own
// (times are seconds the caller measured), no state but GuessTimer's. The node
// supplies what it measured and applies the answer; test_round_gates holds the
// cases each rule was written for. In the global namespace like the rest of
// localizers/.

// What a round is for, decided when it is snapshotted. Every gate asks this,
// never "is a guess pending" and "are we settling" separately.
enum class RoundKind {
  kGuess,     // starts from a pending guess: no gate, no blend, no projection
  kSettling,  // within post_reloc_settle of one: the same, from the odometry prediction
  kTracking,  // the ordinary round
};

// How a round that reached align() ended. The node's commitRound handles each
// one, and is the only place that does; the `loc stats:` counters are indexed
// by it.
enum class RoundOutcome {
  kAccepted,
  kNotConverged,
  kLowInliers,
  kDegenerate,
  kJumpRejected,
  kSuperseded,  // a reset_odometry began while it was registering: its result is dropped
};
constexpr std::size_t kRoundOutcomes = 6;

// ---- Motion gate -----------------------------------------------------------
// update_hz is a ceiling on re-registration, not a schedule. A parked robot's
// correct offset is a constant, and re-solving it only resamples GICP's noise.

struct MotionGateConfig
{
  double min_trans = 0.05;    // m of odometry since the last accepted round
  double min_rot = 0.02;      // rad
  double max_interval = 2.0;  // s: re-register this often even when parked
  double static_alpha = 0.1;  // blend weight of such a backstop round
};

// nullopt: parked and recently registered, rebroadcast the offset and skip
// GICP. Otherwise the weight the result is blended in with: 1 when the robot
// moved, so driving picks up no lag, static_alpha for a backstop refresh. The
// first round ever (`has_reg` false) is never skipped.
inline std::optional<double> motionGate(
  double moved_trans, double moved_rot, double since_last_reg, bool has_reg,
  const MotionGateConfig & cfg)
{
  const bool moved = moved_trans > cfg.min_trans || moved_rot > cfg.min_rot;
  const bool stale = since_last_reg > cfg.max_interval;
  if (has_reg && !moved && !stale) return std::nullopt;
  return moved ? 1.0 : cfg.static_alpha;
}

// ---- Lost back-off ---------------------------------------------------------
// A round that does not converge runs the rough stage to its iteration cap, and
// the motion gate never holds a lost robot back, so it would retry at update_hz
// on CPU that is Point-LIO's.

struct LostBackoffConfig
{
  int after_rounds = 25;  // consecutive rounds that did not converge
  double interval = 1.0;  // s between tries once that many have; <= 0: off
};

// The streak has reached the threshold: the node is backing off.
inline bool lostBackoffActive(int not_converged_streak, const LostBackoffConfig & cfg)
{
  return cfg.interval > 0.0 && not_converged_streak >= cfg.after_rounds;
}

// Skip this tick: backing off, and the last failed try was less than
// `interval` ago. Only a tracking round is held; a guess is a way out.
inline bool lostBackoffHolds(
  int not_converged_streak, double since_last_failure, const LostBackoffConfig & cfg)
{
  return lostBackoffActive(not_converged_streak, cfg) && since_last_failure < cfg.interval;
}

// ---- Jump gate -------------------------------------------------------------
// A registration whose body pose is further from the last ACCEPTED one than
// the robot could have moved meanwhile is dropped: the solution landed in
// another basin. The reference is never the odometry prediction, which is
// garbage when Point-LIO diverges while GICP's answer is right.

struct JumpGateConfig
{
  bool enabled = true;
  double max_speed = 1.5;      // m/s
  double max_rot_speed = 1.5;  // rad/s
  // After this many rejections in a row the next round is accepted regardless:
  // by then it is the reference that is suspect. The gate must never freeze
  // the TF on a wrong basin for good.
  int max_reject_streak = 5;
};

// The interval the allowance is taken over is never shorter than this: two
// scans 0.1 s apart, or one scan registered twice, where the correction alone
// is the motion.
constexpr double kJumpGateMinDt = 0.2;

enum class JumpDecision { kAccept, kReject, kForceAccept };

// `scan_dt` is the two scans' stamp difference, never the timer's period: the
// poses compared belong to those scans, and the 10 Hz scans do not line up
// with the 5 Hz rounds. `reject_streak` is the rejections before this round.
inline JumpDecision jumpGate(
  double jump_t, double jump_r, double scan_dt, int reject_streak, const JumpGateConfig & cfg)
{
  const double dt = std::max(scan_dt, kJumpGateMinDt);
  const bool over = jump_t > cfg.max_speed * dt || jump_r > cfg.max_rot_speed * dt;
  if (!over) return JumpDecision::kAccept;
  return reject_streak + 1 <= cfg.max_reject_streak ? JumpDecision::kReject
                                                    : JumpDecision::kForceAccept;
}

// ---- Guess timeout ---------------------------------------------------------
// A guess the timer cannot converge on used to be retried every round for
// ever, with the TF frozen on the old offset. The clock starts when the timer
// first sees a guess and restarts on a different one; the same pose sent again
// does not restart it, or a sender repeating its guess would never be timed.
class GuessTimer
{
public:
  // True once `guess` has been pending, unchanged, for longer than `timeout`:
  // the caller withdraws it. The timer is cleared with it.
  bool expired(const Eigen::Matrix4f & guess, double now, double timeout)
  {
    if (!m_seen || m_seen->pose != guess) {
      m_seen = Seen{guess, now};
      return false;
    }
    if (now - m_seen->since <= timeout) return false;
    m_seen.reset();
    return true;
  }

  // No guess is being timed: none pending, one a service owns, or one that
  // converged.
  void clear() { m_seen.reset(); }

private:
  struct Seen
  {
    Eigen::Matrix4f pose;
    double since;
  };
  std::optional<Seen> m_seen;
};
