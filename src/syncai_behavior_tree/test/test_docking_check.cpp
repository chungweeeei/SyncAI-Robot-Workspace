#include <gtest/gtest.h>

#include "syncai_behavior_tree/docking_check.hpp"

using syncai_behavior_tree::DockingCheck;
using syncai_behavior_tree::UndockingCheck;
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

TEST(DockingCheck, DockedIsChargingOrOnTheContacts)
{
  EXPECT_TRUE(DockingCheck::isDocked(DockingCheck::kCharging));
  EXPECT_TRUE(DockingCheck::isDocked(DockingCheck::kDockedNotCharging));
  EXPECT_FALSE(DockingCheck::isDocked(DockingCheck::kIdle));
  EXPECT_FALSE(DockingCheck::isDocked(DockingCheck::kEntering));
  EXPECT_FALSE(DockingCheck::isDocked(DockingCheck::kExiting));
  EXPECT_FALSE(DockingCheck::isDocked(DockingCheck::kError));
}

TEST(DockingCheck, UnsettledIsEnteringExitingOrError)
{
  EXPECT_TRUE(DockingCheck::isUnsettled(DockingCheck::kEntering));
  EXPECT_TRUE(DockingCheck::isUnsettled(DockingCheck::kExiting));
  EXPECT_TRUE(DockingCheck::isUnsettled(DockingCheck::kError));
  EXPECT_FALSE(DockingCheck::isUnsettled(DockingCheck::kIdle));
  EXPECT_FALSE(DockingCheck::isUnsettled(DockingCheck::kCharging));
  EXPECT_FALSE(DockingCheck::isUnsettled(DockingCheck::kDockedNotCharging));
}

TEST(UndockingCheck, ChargingExitingIdleSucceeds)
{
  UndockingCheck check;
  EXPECT_EQ(check.start(true, DockingCheck::kCharging), UndockingCheck::Verdict::kWaiting);
  EXPECT_EQ(check.add(DockingCheck::kExiting), UndockingCheck::Verdict::kWaiting);
  EXPECT_EQ(check.add(DockingCheck::kIdle), UndockingCheck::Verdict::kUndocked);
}

TEST(UndockingCheck, IdleAtTheStartIsAlreadyOff)
{
  UndockingCheck check;
  EXPECT_EQ(check.start(true, DockingCheck::kIdle), UndockingCheck::Verdict::kUndocked);
  EXPECT_EQ(check.start(false, 0), UndockingCheck::Verdict::kWaiting);
}

TEST(UndockingCheck, ErrorOrBackOnTheDockFails)
{
  UndockingCheck check;
  check.start(true, DockingCheck::kCharging);
  EXPECT_EQ(check.add(DockingCheck::kError), UndockingCheck::Verdict::kFailed);

  check.start(true, DockingCheck::kCharging);
  // Charging again before any exiting: the command not taken yet, keep waiting
  EXPECT_EQ(check.add(DockingCheck::kCharging), UndockingCheck::Verdict::kWaiting);
  check.add(DockingCheck::kExiting);
  EXPECT_EQ(check.add(DockingCheck::kCharging), UndockingCheck::Verdict::kFailed);

  // Exiting held at the start counts too
  check.start(true, DockingCheck::kExiting);
  EXPECT_EQ(check.add(DockingCheck::kDockedNotCharging), UndockingCheck::Verdict::kFailed);
}
