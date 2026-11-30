#include <gtest/gtest.h>

#include "syncai_behavior_tree/docking_check.hpp"

using syncai_behavior_tree::DockingCheck;
using Verdict = DockingCheck::Verdict;

TEST(DockingCheck, EnteringThenChargingSucceeds)
{
  DockingCheck check;
  EXPECT_EQ(check.start(true, DockingCheck::kIdle), Verdict::kWaiting);
  EXPECT_EQ(check.add(DockingCheck::kEntering), Verdict::kWaiting);
  EXPECT_EQ(check.add(DockingCheck::kCharging), Verdict::kCharging);
}

TEST(DockingCheck, AlreadyChargingSucceedsAtOnce)
{
  DockingCheck check;
  EXPECT_EQ(check.start(true, DockingCheck::kCharging), Verdict::kCharging);
}

TEST(DockingCheck, AStaleFailureDoesNotFailTheRun)
{
  DockingCheck check;
  EXPECT_EQ(check.start(true, DockingCheck::kError), Verdict::kWaiting);
  EXPECT_EQ(check.start(true, DockingCheck::kDockedNotCharging), Verdict::kWaiting);
  EXPECT_EQ(check.start(false, 0), Verdict::kWaiting);
}

TEST(DockingCheck, ErrorOrNoCurrentDuringTheRunFails)
{
  DockingCheck check;
  check.start(true, DockingCheck::kIdle);
  EXPECT_EQ(check.add(DockingCheck::kError), Verdict::kFailed);
  check.start(true, DockingCheck::kIdle);
  check.add(DockingCheck::kEntering);
  EXPECT_EQ(check.add(DockingCheck::kDockedNotCharging), Verdict::kFailed);
}

TEST(DockingCheck, BackToIdleFailsOnlyAfterEntering)
{
  DockingCheck check;
  check.start(true, DockingCheck::kError);
  // The stale error clearing before the command took effect
  EXPECT_EQ(check.add(DockingCheck::kIdle), Verdict::kWaiting);
  EXPECT_EQ(check.add(DockingCheck::kEntering), Verdict::kWaiting);
  EXPECT_EQ(check.add(DockingCheck::kIdle), Verdict::kFailed);
  // A new run forgets the entering
  check.start(true, DockingCheck::kIdle);
  EXPECT_EQ(check.add(DockingCheck::kIdle), Verdict::kWaiting);
}

TEST(DockingCheck, ExitingAndUnknownKeepWaiting)
{
  DockingCheck check;
  check.start(false, 0);
  EXPECT_EQ(check.add(DockingCheck::kExiting), Verdict::kWaiting);
  EXPECT_EQ(check.add(42), Verdict::kWaiting);
  EXPECT_STREQ(DockingCheck::name(42), "unknown");
}
