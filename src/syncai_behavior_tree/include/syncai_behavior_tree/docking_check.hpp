#ifndef SYNCAI_BEHAVIOR_TREE__DOCKING_CHECK_HPP_
#define SYNCAI_BEHAVIOR_TREE__DOCKING_CHECK_HPP_

#include <cstdint>

namespace syncai_behavior_tree
{

/**
 * @brief The judgement of WaitForDocking, ROS-free for test_docking_check:
 * how a robot that docks itself (the Lynx M20) reports its docking, read
 * off driver_manager's latched `charge_status` (BasicStatus.Charge).
 *
 * charge_status is published on each change only, and latched, so the value
 * a run starts with may be from before it: a 4 left by an earlier attempt
 * must not fail this one. Hence:
 * - CHARGING succeeds whenever it is seen, the first value included (a
 *   robot already charging on the dock has nothing left to do).
 * - ERROR and DOCKED_NOT_CHARGING fail only when they arrive during the run.
 * - Back to IDLE during the run, after ENTERING was seen, fails: the robot
 *   gave the docking up (the manual's "No Current" right at the dock ends
 *   with the robot leaving it).
 * Anything else keeps waiting; the timeout is the caller's.
 */
class DockingCheck
{
public:
  // BasicStatus.Charge (Lynx M20 Software Development Manual, 1.3.1.1)
  static constexpr uint8_t kIdle = 0;
  static constexpr uint8_t kEntering = 1;
  static constexpr uint8_t kCharging = 2;
  static constexpr uint8_t kExiting = 3;
  static constexpr uint8_t kError = 4;
  static constexpr uint8_t kDockedNotCharging = 5;

  enum class Verdict { kWaiting, kCharging, kFailed };

  /// The value held when the run starts (the latched one), if any
  Verdict start(bool has_value, uint8_t value)
  {
    entered_ = false;
    return has_value && value == kCharging ? Verdict::kCharging : Verdict::kWaiting;
  }

  /// A value received during the run
  Verdict add(uint8_t value)
  {
    switch (value) {
      case kCharging:
        return Verdict::kCharging;
      case kEntering:
        entered_ = true;
        return Verdict::kWaiting;
      case kError:
      case kDockedNotCharging:
        return Verdict::kFailed;
      case kIdle:
        return entered_ ? Verdict::kFailed : Verdict::kWaiting;
      default:
        return Verdict::kWaiting;
    }
  }

  static const char * name(uint8_t value)
  {
    switch (value) {
      case kIdle:
        return "idle";
      case kEntering:
        return "entering dock";
      case kCharging:
        return "charging";
      case kExiting:
        return "exiting dock";
      case kError:
        return "error";
      case kDockedNotCharging:
        return "on the dock, not charging";
      default:
        return "unknown";
    }
  }

private:
  bool entered_{false};
};

}  // namespace syncai_behavior_tree

#endif  // SYNCAI_BEHAVIOR_TREE__DOCKING_CHECK_HPP_
