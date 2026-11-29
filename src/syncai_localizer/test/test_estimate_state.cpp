// EstimateState: the guess the services queue and the timer takes, accepts or
// withdraws. The cases are the rules each caller relies on, not the node's
// timing.

#include <gtest/gtest.h>

#include "syncai_localizer/localizers/estimate_state.h"

namespace
{
Eigen::Matrix4f poseAt(float x)
{
  Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
  pose(0, 3) = x;
  return pose;
}
}  // namespace

TEST(EstimateState, StartsWithNoMapNoGuessAndTheSeededEpoch)
{
  const EstimateState state(42);
  const auto s = state.snapshot();
  EXPECT_TRUE(s.map.empty());
  EXPECT_FALSE(s.pending);
  EXPECT_FALSE(s.converged);
  EXPECT_FALSE(s.established);
  EXPECT_EQ(s.epoch, 42u);
}

// syncai_robot_state withdraws a confirmation on any other epoch, so a guess
// that does not change it would leave a confirmed robot confirmed.
TEST(EstimateState, EveryQueuedGuessClearsConvergedAndChangesTheEpoch)
{
  EstimateState state;
  state.queue(poseAt(1.0f), GuessOwner::kTimer);
  ASSERT_TRUE(state.accept(poseAt(1.0f)));
  const auto before = state.snapshot();
  ASSERT_TRUE(before.converged);

  state.queue(poseAt(2.0f), GuessOwner::kService);
  const auto after = state.snapshot();
  EXPECT_FALSE(after.converged);
  EXPECT_NE(after.epoch, before.epoch);
  ASSERT_TRUE(after.pending);
  EXPECT_EQ(after.pending->pose, poseAt(2.0f));
  EXPECT_EQ(after.pending->owner, GuessOwner::kService);

  // The same pose again is still a new request.
  state.queue(poseAt(2.0f), GuessOwner::kService);
  EXPECT_NE(state.snapshot().epoch, after.epoch);
}

TEST(EstimateState, AcceptTurnsThePendingGuessIntoAnEstablishedPose)
{
  EstimateState state;
  EXPECT_FALSE(state.accept(std::nullopt)) << "nothing pending: a tracking round changes nothing";
  EXPECT_FALSE(state.snapshot().converged);

  state.queue(poseAt(1.0f), GuessOwner::kTimer);
  EXPECT_TRUE(state.accept(poseAt(1.0f)));
  const auto s = state.snapshot();
  EXPECT_FALSE(s.pending);
  EXPECT_TRUE(s.converged);
  EXPECT_TRUE(s.established);

  EXPECT_FALSE(state.accept(std::nullopt)) << "later rounds have no guess to accept";
  EXPECT_TRUE(state.snapshot().converged);
}

// A round takes ~50 ms of each 200 ms while the robot moves, and a guess can be
// queued in the middle of one. That round registered from something else, so
// its success says nothing about the new guess: relocalize_check must not
// answer true for a guess no round has tried.
TEST(EstimateState, AGuessQueuedDuringARoundIsNotAcceptedByThatRound)
{
  // The round began as an odometry-fed one.
  EstimateState tracking;
  tracking.queue(poseAt(2.0f), GuessOwner::kTimer);
  EXPECT_FALSE(tracking.accept(std::nullopt));
  auto s = tracking.snapshot();
  ASSERT_TRUE(s.pending);
  EXPECT_EQ(s.pending->pose, poseAt(2.0f));
  EXPECT_FALSE(s.converged);
  EXPECT_FALSE(s.established);

  // The round began from an older guess.
  EstimateState replaced;
  replaced.queue(poseAt(1.0f), GuessOwner::kTimer);
  replaced.queue(poseAt(2.0f), GuessOwner::kTimer);
  EXPECT_FALSE(replaced.accept(poseAt(1.0f)));
  s = replaced.snapshot();
  ASSERT_TRUE(s.pending);
  EXPECT_EQ(s.pending->pose, poseAt(2.0f));
  EXPECT_FALSE(s.converged);

  // The next round takes the new guess and may accept it.
  EXPECT_TRUE(replaced.accept(poseAt(2.0f)));
  EXPECT_TRUE(replaced.snapshot().converged);
}

// reset_odometry queues its seed and handOverAndAwait queues the same pose
// again; the round between the two took the first and must still count.
TEST(EstimateState, TheSamePoseQueuedAgainIsStillTheGuessTheRoundTook)
{
  EstimateState state;
  state.queue(poseAt(1.0f), GuessOwner::kService);
  state.queue(poseAt(1.0f), GuessOwner::kService);
  EXPECT_TRUE(state.accept(poseAt(1.0f)));
}

// The timer's guess_timeout_sec and a service's deadline both withdraw the
// guess they saw; a newer one that replaced it has its own clock.
TEST(EstimateState, WithdrawDropsOnlyTheGuessItNames)
{
  EstimateState state;
  state.queue(poseAt(1.0f), GuessOwner::kTimer);
  state.queue(poseAt(2.0f), GuessOwner::kTimer);

  EXPECT_FALSE(state.withdraw(poseAt(1.0f)));
  ASSERT_TRUE(state.snapshot().pending);
  EXPECT_EQ(state.snapshot().pending->pose, poseAt(2.0f));

  EXPECT_TRUE(state.withdraw(poseAt(2.0f)));
  EXPECT_FALSE(state.snapshot().pending);
  EXPECT_FALSE(state.withdraw(poseAt(2.0f)));
}

// A withdrawn guess leaves the estimate as it was: not converged again, and
// not established if it never was.
TEST(EstimateState, WithdrawLeavesConvergedAndEstablishedAlone)
{
  EstimateState state;
  state.queue(poseAt(1.0f), GuessOwner::kTimer);
  ASSERT_TRUE(state.withdraw(poseAt(1.0f)));
  auto s = state.snapshot();
  EXPECT_FALSE(s.converged);
  EXPECT_FALSE(s.established);

  state.queue(poseAt(1.0f), GuessOwner::kTimer);
  ASSERT_TRUE(state.accept(poseAt(1.0f)));
  state.queue(poseAt(3.0f), GuessOwner::kTimer);
  ASSERT_TRUE(state.withdraw(poseAt(3.0f)));
  s = state.snapshot();
  EXPECT_FALSE(s.converged) << "the queued guess cleared it; withdrawing does not bring it back";
  EXPECT_TRUE(s.established);
}

TEST(EstimateState, MapLoadNamesTheMapChangesTheEpochAndUnestablishesThePose)
{
  EstimateState state;
  state.onMapLoaded("dp");
  state.queue(poseAt(1.0f), GuessOwner::kTimer);
  ASSERT_TRUE(state.accept(poseAt(1.0f)));
  const auto before = state.snapshot();
  ASSERT_TRUE(before.established);

  state.onMapLoaded("dp_2f");
  const auto after = state.snapshot();
  EXPECT_EQ(after.map, "dp_2f");
  EXPECT_FALSE(after.established);
  EXPECT_NE(after.epoch, before.epoch);
  // relocalize_check's answer is about the last guess, which a map load is not.
  EXPECT_TRUE(after.converged);
}

// How a waiting service tells that its guess was replaced: by the pose queued
// last, whether or not it is still pending.
TEST(EstimateState, LatestGuessFollowsTheLastQueueNotThePendingOne)
{
  EstimateState state;
  state.queue(poseAt(1.0f), GuessOwner::kService);
  EXPECT_TRUE(state.isLatestGuess(poseAt(1.0f)));

  ASSERT_TRUE(state.accept(poseAt(1.0f)));
  EXPECT_TRUE(state.isLatestGuess(poseAt(1.0f))) << "accepted, not replaced";

  state.queue(poseAt(2.0f), GuessOwner::kTimer);
  EXPECT_FALSE(state.isLatestGuess(poseAt(1.0f)));
  ASSERT_TRUE(state.withdraw(poseAt(2.0f)));
  EXPECT_FALSE(state.isLatestGuess(poseAt(1.0f))) << "a withdrawn replacement still replaced it";
}
