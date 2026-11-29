#pragma once
#include <deque>
#include <optional>
#include <string>

#include "syncai_localizer/localizers/round_gates.h"

// The health log's judgement: one state for the whole node, from the last few
// seconds of rounds, Point-LIO's speed, and what is pending. It judges and
// does not act -- the TF and relocalize_check are untouched; only the last
// pose file reads the state, to hold its writes while Point-LIO is suspect.
// No ROS, times in seconds from the caller's clock; test_health_judge has the
// cases. In the global namespace like the rest of localizers/.

// LOCALIZING and RESETTING are expected on the way to OK and are logged at
// INFO; entering any of the others except OK is a WARN. healthSeverity, not the
// order here, says which of two is worse.
enum class Health {
  kNoMap,        // nothing to register against: identity map -> local_frame
  kNoOdom,       // no synchronised cloud + odom within odom_timeout
  kResetting,    // reset_odometry holds the pipeline while Point-LIO restarts
  kLocalizing,   // a guess is pending (relocalize, initialpose, boot, services)
  kUnlocalized,  // tracking, but no guess has ever converged on this map
  kLost,         // diverging Point-LIO, or lost_backoff's streak reached
  kDegraded,     // tracking with large corrections or dropped rounds
  kOk,
};

const char * healthName(Health h);

// What a state says about the TF, for "is this change for the worse": a worse
// state is logged at once, a better one after recover_sec. Equal ranks switch
// at once too.
int healthSeverity(Health h);

// The states an operator has to act on, or at least look at.
bool healthIsWarning(Health h);

// One registration round as the health log sees it.
struct HealthRound
{
  double time = 0.0;  // wall seconds, the caller's clock
  RoundOutcome outcome = RoundOutcome::kAccepted;
  // A guess or settle round: a discontinuity by design, so its correction
  // and its failures say nothing about tracking quality.
  bool guess = false;
  // Accepted tracking rounds only: GICP's pose against the odometry
  // prediction (m / rad), the refine inlier ratio and fitness.
  bool has_corr = false;
  double corr_t = 0.0;
  double corr_r = 0.0;
  double inlier_ratio = 0.0;
  double fitness = 0.0;
};

// Every threshold is a first guess from one incident's log, not a measured
// value: the tests pass their own and assert on none of these.
struct HealthConfig
{
  double window = 10.0;              // s of rounds and LIO speeds judged
  double max_lio_speed = 1.5;        // m/s between two scans: LOST above it
  double degraded_mean_corr = 0.04;  // m, mean correction of the window
  double degraded_max_corr = 0.20;   // m, largest
  int degraded_rejects = 2;          // rounds in the window not accepted
  double odom_timeout = 1.0;         // s without a cloud + odom pair: NO_ODOM
  double recover_sec = 5.0;          // a better state must hold this long
  int lost_after_rounds = 25;        // lost_backoff.after_rounds
};

// The window's rounds, counted. Guess and settle rounds are counted apart: a
// pending guess is LOCALIZING whatever they did.
struct WindowStats
{
  int accepted = 0;
  int not_converged = 0;
  int low_inliers = 0;
  int degenerate = 0;
  int jump_rejected = 0;
  int guess_rounds = 0;
  int corr_n = 0;
  double corr_sum = 0.0;
  double corr_max = 0.0;
  double corr_r_max = 0.0;
  int inl_n = 0;
  double inl_sum = 0.0;
  double inl_min = 1.0;
  double fit_max = 0.0;
  // When the newest accepted round of any kind ran; none in the window: nullopt.
  std::optional<double> last_accepted;

  double corrMean() const { return corr_n > 0 ? corr_sum / corr_n : 0.0; }
  int rejects() const { return not_converged + low_inliers + degenerate + jump_rejected; }
};

WindowStats summarizeWindow(const std::deque<HealthRound> & rounds);

struct HealthInputs
{
  bool map_loaded = false;
  bool resetting = false;  // reset_odometry holds the pipeline
  bool received = false;   // a cloud + odom pair has ever arrived
  double since_last_pair = 0.0;
  double lio_max = 0.0;  // Point-LIO's fastest speed between two scans in the window
  bool guess_pending = false;
  int not_converged_streak = 0;
  bool established = false;  // a guess has converged on this map
  WindowStats stats;
  // For the reasons' wording only.
  std::string map;
  std::string odom_topic;
  std::string cloud_topic;
};

struct HealthVerdict
{
  Health state = Health::kOk;
  // Every reason that holds for the state, "; "-joined; empty for OK.
  std::string why;
};

// First match wins: no map, resetting, no odometry, Point-LIO too fast (ahead
// of a pending guess: a guess registered against a diverging Point-LIO does
// not hold), a pending guess, the lost streak, never localized, then DEGRADED
// with its reasons or OK.
HealthVerdict judgeHealth(const HealthInputs & in, const HealthConfig & cfg);

// The state the log last reported, with its hysteresis: a worse state is taken
// at once, a better one only once it has been judged for recover_sec, or a
// window edge flips OK / DEGRADED every round. LOCALIZING and RESETTING are
// events, not a window edge, and are taken at once whichever way they point.
class HealthHysteresis
{
public:
  struct Transition
  {
    std::optional<Health> from;  // nullopt: the first report
    Health to = Health::kOk;
    double held = 0.0;  // how long `from` had been the state
  };

  // The change to log, if the judged state becomes the reported one.
  std::optional<Transition> update(const HealthVerdict & judged, double now, double recover_sec);

  Health state() const { return m_state; }
  double since() const { return m_since; }
  const std::string & reason() const { return m_reason; }

private:
  struct Candidate
  {
    Health state;
    double since;
  };
  bool m_reported = false;
  Health m_state = Health::kNoOdom;
  double m_since = 0.0;
  std::string m_reason;
  // A better state waiting out recover_sec.
  std::optional<Candidate> m_candidate;
};
