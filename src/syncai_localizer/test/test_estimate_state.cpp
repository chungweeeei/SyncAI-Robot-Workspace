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
  ASSERT_TRUE(state.accept());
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
  EXPECT_FALSE(state.accept()) << "nothing pending: a tracking round changes nothing";
  EXPECT_FALSE(state.snapshot().converged);

  state.queue(poseAt(1.0f), GuessOwner::kTimer);
  EXPECT_TRUE(state.accept());
  const auto s = state.snapshot();
  EXPECT_FALSE(s.pending);
  EXPECT_TRUE(s.converged);
  EXPECT_TRUE(s.established);

  EXPECT_FALSE(state.accept()) << "later rounds have no guess to accept";
  EXPECT_TRUE(state.snapshot().converged);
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
  ASSERT_TRUE(state.accept());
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
  ASSERT_TRUE(state.accept());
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

  ASSERT_TRUE(state.accept());
  EXPECT_TRUE(state.isLatestGuess(poseAt(1.0f))) << "accepted, not replaced";

  state.queue(poseAt(2.0f), GuessOwner::kTimer);
  EXPECT_FALSE(state.isLatestGuess(poseAt(1.0f)));
  ASSERT_TRUE(state.withdraw(poseAt(2.0f)));
  EXPECT_FALSE(state.isLatestGuess(poseAt(1.0f))) << "a withdrawn replacement still replaced it";
}
