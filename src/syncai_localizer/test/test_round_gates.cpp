// The rules that decide whether the timer registers a round and keeps its
// result (localizers/round_gates.h). Each test passes its own thresholds: the
// shipped ones are first guesses and the logic must hold for any.

#include <gtest/gtest.h>

#include "syncai_localizer/localizers/round_gates.h"

namespace
{
Eigen::Matrix4f poseAt(float x)
{
  Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
  pose(0, 3) = x;
  return pose;
}
}  // namespace

// ---- Motion gate

TEST(MotionGate, AParkedRobotThatRegisteredRecentlySkipsTheRound)
{
  const MotionGateConfig cfg{0.05, 0.02, 2.0, 0.1};
  EXPECT_FALSE(motionGate(0.01, 0.005, 0.5, true, cfg));
  // Exactly at a threshold is still "not moved" / "not stale".
  EXPECT_FALSE(motionGate(0.05, 0.02, 2.0, true, cfg));
}

TEST(MotionGate, MotionRegistersAtFullWeight)
{
  const MotionGateConfig cfg{0.05, 0.02, 2.0, 0.1};
  EXPECT_EQ(motionGate(0.06, 0.0, 0.2, true, cfg), 1.0);
  EXPECT_EQ(motionGate(0.0, 0.03, 0.2, true, cfg), 1.0) << "turning in place is motion";
  EXPECT_EQ(motionGate(0.06, 0.0, 5.0, true, cfg), 1.0) << "moved and stale: no lag while driving";
}

// The failure direction the gate must take is "jitter partly suppressed",
// never "frozen on a stale pose": a parked robot still re-registers, eased in.
TEST(MotionGate, AParkedRobotIsRefreshedAfterTheBackstopIntervalAtTheBlendWeight)
{
  const MotionGateConfig cfg{0.05, 0.02, 2.0, 0.1};
  EXPECT_EQ(motionGate(0.0, 0.0, 2.01, true, cfg), 0.1);
}

TEST(MotionGate, TheFirstRoundEverIsNeverSkipped)
{
  const MotionGateConfig cfg{0.05, 0.02, 2.0, 0.1};
  EXPECT_TRUE(motionGate(0.0, 0.0, 0.0, false, cfg).has_value());
}

// ---- Lost back-off

TEST(LostBackoff, HoldsATickOnlyOnceTheStreakIsReachedAndTheLastTryIsRecent)
{
  const LostBackoffConfig cfg{25, 1.0};
  EXPECT_FALSE(lostBackoffHolds(24, 0.2, cfg)) << "below the streak: full rate";
  EXPECT_TRUE(lostBackoffHolds(25, 0.2, cfg));
  EXPECT_TRUE(lostBackoffHolds(400, 0.99, cfg));
  EXPECT_FALSE(lostBackoffHolds(25, 1.0, cfg)) << "the interval has passed: try again";
}

TEST(LostBackoff, AnIntervalOfZeroOrLessTurnsItOff)
{
  EXPECT_FALSE(lostBackoffActive(1000, LostBackoffConfig{25, 0.0}));
  EXPECT_FALSE(lostBackoffHolds(1000, 0.0, LostBackoffConfig{25, -1.0}));
  EXPECT_TRUE(lostBackoffActive(25, LostBackoffConfig{25, 1.0}));
}

// ---- Jump gate

// 2026-10-23: the allowance was taken over the timer's 0.2 s while the scans
// compared were 0.3-0.5 s apart, so a robot walking at 0.7-1.1 m/s read as
// 1.6-3 m/s and correct rounds were rejected. Over the scans' own interval
// that walk is inside 1.5 m/s.
TEST(JumpGate, AWalkingRobotIsAcceptedOverTheScansOwnInterval)
{
  const JumpGateConfig cfg{true, 1.5, 1.5, 5};
  for (const double scan_dt : {0.3, 0.4, 0.5}) {
    for (const double speed : {0.7, 0.9, 1.1}) {
      EXPECT_EQ(jumpGate(speed * scan_dt, 0.0, scan_dt, 0, cfg), JumpDecision::kAccept)
        << speed << " m/s over " << scan_dt << " s";
    }
  }
  // The same displacement over the timer's period is what used to be rejected.
  EXPECT_EQ(jumpGate(1.1 * 0.5, 0.0, 0.2, 0, cfg), JumpDecision::kReject);
}

// Two scans 0.1 s apart, or one scan registered twice: the correction alone is
// the motion, and the floor on dt is what leaves room for it.
TEST(JumpGate, TheIntervalNeverGoesBelowTheFloor)
{
  const JumpGateConfig cfg{true, 1.5, 1.5, 5};
  EXPECT_EQ(jumpGate(0.25, 0.0, 0.0, 0, cfg), JumpDecision::kAccept);
  EXPECT_EQ(jumpGate(0.25, 0.0, 0.1, 0, cfg), JumpDecision::kAccept);
  EXPECT_EQ(jumpGate(0.31, 0.0, 0.1, 0, cfg), JumpDecision::kReject);
}

TEST(JumpGate, ARotationJumpIsRejectedLikeATranslationOne)
{
  const JumpGateConfig cfg{true, 1.5, 1.5, 5};
  EXPECT_EQ(jumpGate(0.0, 1.0, 0.4, 0, cfg), JumpDecision::kReject);
  EXPECT_EQ(jumpGate(0.0, 0.5, 0.4, 0, cfg), JumpDecision::kAccept);
}

// By the sixth round in a row it is the reference that is suspect, not the
// solution: the gate must not freeze the TF on a wrong basin for good.
TEST(JumpGate, AfterTheStreakCapTheJumpIsAccepted)
{
  const JumpGateConfig cfg{true, 1.5, 1.5, 5};
  for (int streak = 0; streak < 5; ++streak) {
    EXPECT_EQ(jumpGate(5.0, 0.0, 0.4, streak, cfg), JumpDecision::kReject) << streak;
  }
  EXPECT_EQ(jumpGate(5.0, 0.0, 0.4, 5, cfg), JumpDecision::kForceAccept);
}

// ---- Guess timeout

TEST(GuessTimer, AGuessExpiresOnceItHasBeenSeenLongerThanTheTimeout)
{
  GuessTimer timer;
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 100.0, 10.0)) << "first sight starts the clock";
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 110.0, 10.0));
  EXPECT_TRUE(timer.expired(poseAt(1.0f), 110.1, 10.0));
  // Withdrawn with it: the same pose queued again is a new guess.
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 110.2, 10.0));
}

TEST(GuessTimer, ADifferentGuessRestartsTheClock)
{
  GuessTimer timer;
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 100.0, 10.0));
  EXPECT_FALSE(timer.expired(poseAt(2.0f), 109.0, 10.0));
  EXPECT_FALSE(timer.expired(poseAt(2.0f), 118.0, 10.0));
  EXPECT_TRUE(timer.expired(poseAt(2.0f), 119.5, 10.0));
}

// A sender that repeats its guess every few seconds must still be timed: the
// same pose is the same guess.
TEST(GuessTimer, TheSamePoseSeenAgainDoesNotRestartTheClock)
{
  GuessTimer timer;
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 100.0, 10.0));
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 104.0, 10.0));
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 108.0, 10.0));
  EXPECT_TRUE(timer.expired(poseAt(1.0f), 112.0, 10.0));
}

TEST(GuessTimer, ClearForgetsTheGuessBeingTimed)
{
  GuessTimer timer;
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 100.0, 10.0));
  timer.clear();
  EXPECT_FALSE(timer.expired(poseAt(1.0f), 200.0, 10.0)) << "seen for the first time again";
}
