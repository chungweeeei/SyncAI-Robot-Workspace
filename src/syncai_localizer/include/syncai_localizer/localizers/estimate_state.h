#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

// What the node knows about its estimate besides the offset itself: the map it
// is on, the guess waiting for the timer, and whether the last guess converged.
// One type with its own lock, because the services queue a guess and the timer
// takes, accepts or withdraws it, and each of them has to leave these fields
// consistent with one another. No ROS in it; in the global namespace like the
// rest of localizers/.

// Who withdraws a guess the timer cannot converge on: the timer itself after
// guess_timeout_sec, or the service that queued it, on its own deadline
// (auto_localize, reset_odometry).
enum class GuessOwner { kTimer, kService };

struct PendingGuess
{
  Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();  // map_T_body
  GuessOwner owner = GuessOwner::kTimer;
};

class EstimateState
{
public:
  struct Snapshot
  {
    // The loaded map's name as [map] name spells it; "" with no map.
    std::string map;
    std::optional<PendingGuess> pending;
    // The last guess converged: relocalize_check's answer.
    bool converged = false;
    // A guess has converged on this map since it was loaded. Until then
    // nothing is written to the last pose file.
    bool established = false;
    // Names the estimate for localization_status: syncai_robot_state withdraws
    // an operator's confirmation when it sees another value.
    std::uint64_t epoch = 0;
  };

  // The node seeds `first_epoch` from the wall clock. Counted from zero, boot +
  // map load + boot guess reaches the same value on every run, and a
  // confirmation would survive a restarted localizer.
  explicit EstimateState(std::uint64_t first_epoch = 0);

  // A new estimate is asked for: `pose` replaces whatever was pending,
  // converged is cleared and the epoch changes. Every way a guess reaches the
  // timer goes through here, so that those three stay one event.
  void queue(const Eigen::Matrix4f & pose, GuessOwner owner);

  // Drops the pending guess if it is still `pose`; one that replaced it since
  // is left alone. True when it was dropped.
  bool withdraw(const Eigen::Matrix4f & pose);

  // The timer registered from `round_guess`, the guess it took when the round
  // began (nullopt: none, an odometry-fed round). The pending guess becomes
  // converged and the pose established only when it is that one: a guess
  // queued while the round was registering has not been tried, and stays
  // pending for the next round. True when it was accepted.
  bool accept(const std::optional<Eigen::Matrix4f> & round_guess);

  // A pose on the previous map, and a confirmation of it, say nothing about
  // this one.
  void onMapLoaded(const std::string & name);

  // Whether `pose` is the guess queued last, pending or not.
  bool isLatestGuess(const Eigen::Matrix4f & pose) const;

  Snapshot snapshot() const;

private:
  mutable std::mutex m_mutex;
  Snapshot m_state;
  Eigen::Matrix4f m_last_queued = Eigen::Matrix4f::Identity();
};
