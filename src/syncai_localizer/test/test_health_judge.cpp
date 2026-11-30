// The health log's judgement (localizers/health_judge.*): which state the
// window's numbers mean, and when the reported state follows it. Each test
// passes its own thresholds; the shipped ones are first guesses.

#include <gtest/gtest.h>

#include "syncai_localizer/localizers/health_judge.h"

namespace
{
HealthConfig config()
{
  HealthConfig cfg;
  cfg.window = 10.0;
  cfg.max_lio_speed = 1.5;
  cfg.degraded_mean_corr = 0.04;
  cfg.degraded_max_corr = 0.20;
  cfg.degraded_rejects = 2;
  cfg.odom_timeout = 1.0;
  cfg.recover_sec = 5.0;
  cfg.lost_after_rounds = 25;
  return cfg;
}

// A robot that is tracking well: every later test changes one thing.
HealthInputs tracking()
{
  HealthInputs in;
  in.map_loaded = true;
  in.received = true;
  in.since_last_pair = 0.1;
  in.lio_max = 0.6;
  in.established = true;
  in.map = "dp";
  in.odom_topic = "/robot01/pointlio/lio_odom";
  in.cloud_topic = "/robot01/pointlio/body_cloud";
  return in;
}

HealthRound accepted(double time, double corr_t, bool guess = false)
{
  HealthRound r;
  r.time = time;
  r.outcome = RoundOutcome::kAccepted;
  r.guess = guess;
  r.has_corr = !guess;
  r.corr_t = corr_t;
  r.corr_r = 0.001;
  r.inlier_ratio = 0.9;
  r.fitness = 0.004;
  return r;
}

HealthRound dropped(double time, RoundOutcome outcome, bool guess = false)
{
  HealthRound r;
  r.time = time;
  r.outcome = outcome;
  r.guess = guess;
  return r;
}

HealthVerdict verdict(Health state, const std::string & why = "")
{
  HealthVerdict v;
  v.state = state;
  v.why = why;
  return v;
}
}  // namespace

// ---- The window

TEST(WindowStats, CountsTrackingRoundsByOutcomeAndGuessRoundsApart)
{
  std::deque<HealthRound> rounds;
  rounds.push_back(accepted(1.0, 0.01));
  rounds.push_back(accepted(1.2, 0.03));
  rounds.push_back(dropped(1.4, RoundOutcome::kNotConverged));
  rounds.push_back(dropped(1.6, RoundOutcome::kJumpRejected));
  rounds.push_back(dropped(1.8, RoundOutcome::kDegenerate));
  rounds.push_back(dropped(2.0, RoundOutcome::kLowInliers));
  // A guess that failed twice and then converged: none of it is tracking quality.
  rounds.push_back(dropped(2.2, RoundOutcome::kNotConverged, true));
  rounds.push_back(dropped(2.4, RoundOutcome::kNotConverged, true));
  rounds.push_back(accepted(2.6, 3.0, true));

  const WindowStats s = summarizeWindow(rounds);
  EXPECT_EQ(s.accepted, 2);
  EXPECT_EQ(s.not_converged, 1);
  EXPECT_EQ(s.jump_rejected, 1);
  EXPECT_EQ(s.degenerate, 1);
  EXPECT_EQ(s.low_inliers, 1);
  EXPECT_EQ(s.rejects(), 4);
  EXPECT_EQ(s.guess_rounds, 3);
  EXPECT_EQ(s.corr_n, 2);
  EXPECT_NEAR(s.corrMean(), 0.02, 1e-12);
  EXPECT_NEAR(s.corr_max, 0.03, 1e-12) << "the guess round's 3 m is a discontinuity by design";
  ASSERT_TRUE(s.last_accepted);
  EXPECT_EQ(*s.last_accepted, 2.6) << "the newest accepted round of any kind";
}

TEST(WindowStats, AnEmptyWindowHasNoLastAcceptedRound)
{
  const WindowStats s = summarizeWindow({});
  EXPECT_FALSE(s.last_accepted);
  EXPECT_EQ(s.corrMean(), 0.0);
  EXPECT_EQ(s.rejects(), 0);
}

// ---- The state

TEST(JudgeHealth, ATrackingRobotIsOk)
{
  const HealthVerdict v = judgeHealth(tracking(), config());
  EXPECT_EQ(v.state, Health::kOk);
  EXPECT_TRUE(v.why.empty());
}

TEST(JudgeHealth, NoMapComesBeforeEverythingElse)
{
  HealthInputs in = tracking();
  in.map_loaded = false;
  in.resetting = true;
  in.received = false;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kNoMap);
}

TEST(JudgeHealth, ResettingComesBeforeTheMissingOdometryItCauses)
{
  HealthInputs in = tracking();
  in.resetting = true;
  in.since_last_pair = 8.0;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kResetting);
}

TEST(JudgeHealth, NoPairYetOrNoneWithinTheTimeoutIsNoOdom)
{
  HealthInputs in = tracking();
  in.received = false;
  HealthVerdict v = judgeHealth(in, config());
  EXPECT_EQ(v.state, Health::kNoOdom);
  EXPECT_NE(v.why.find("received yet"), std::string::npos);
  EXPECT_NE(v.why.find("/robot01/pointlio/lio_odom"), std::string::npos) << "names what to check";

  in = tracking();
  in.since_last_pair = 1.01;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kNoOdom);
  in.since_last_pair = 1.0;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kOk);
}

// robot01, 2026-10-30: a diverging Point-LIO reads 1.3-2.4 m/s minutes before
// it reads 10^4, on a robot that tops out at 0.8.
TEST(JudgeHealth, PointLioFasterThanTheRobotCanMoveIsLost)
{
  for (const double speed : {1.6, 2.4, 1.0e4}) {
    HealthInputs in = tracking();
    in.lio_max = speed;
    const HealthVerdict v = judgeHealth(in, config());
    EXPECT_EQ(v.state, Health::kLost) << speed;
    EXPECT_NE(v.why.find("reset_odometry"), std::string::npos) << "says what to do";
  }
}

// A guess registered against a diverging Point-LIO does not hold, so the
// operator must be told LOST, not LOCALIZING.
TEST(JudgeHealth, ADivergingPointLioIsLostEvenWhileAGuessIsPending)
{
  HealthInputs in = tracking();
  in.lio_max = 2.0;
  in.guess_pending = true;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kLost);
}

// ...but a pending guess is the way out of the lost streak, and says so.
TEST(JudgeHealth, APendingGuessIsLocalizingEvenWithTheLostStreakReached)
{
  HealthInputs in = tracking();
  in.guess_pending = true;
  in.not_converged_streak = 400;
  in.established = false;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kLocalizing);
}

TEST(JudgeHealth, TheLostStreakIsLostAtTheBackoffThreshold)
{
  HealthInputs in = tracking();
  in.not_converged_streak = 24;
  EXPECT_NE(judgeHealth(in, config()).state, Health::kLost);
  in.not_converged_streak = 25;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kLost);
}

// Rounds converge from whatever offset there is, and can do so in the wrong
// place: good numbers on a map nothing was ever localized on are not OK.
TEST(JudgeHealth, TrackingOnAMapNoGuessConvergedOnIsUnlocalized)
{
  HealthInputs in = tracking();
  in.established = false;
  const HealthVerdict v = judgeHealth(in, config());
  EXPECT_EQ(v.state, Health::kUnlocalized);
  EXPECT_NE(v.why.find("'dp'"), std::string::npos);
}

TEST(JudgeHealth, DegradedGivesEveryReasonThatHolds)
{
  HealthInputs in = tracking();
  in.stats.corr_n = 10;
  in.stats.corr_sum = 0.76;  // 7.6 cm mean
  in.stats.corr_max = 0.35;
  in.stats.jump_rejected = 2;
  const HealthVerdict v = judgeHealth(in, config());
  EXPECT_EQ(v.state, Health::kDegraded);
  EXPECT_NE(v.why.find("correction mean 7.6 cm"), std::string::npos) << v.why;
  EXPECT_NE(v.why.find("correction max 35.0 cm"), std::string::npos) << v.why;
  EXPECT_NE(v.why.find("2 rounds dropped"), std::string::npos) << v.why;
}

TEST(JudgeHealth, EachDegradedReasonIsEnoughByItself)
{
  HealthInputs in = tracking();
  in.stats.corr_n = 10;
  in.stats.corr_sum = 0.41;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kDegraded) << "mean";

  in = tracking();
  in.stats.corr_n = 10;
  in.stats.corr_sum = 0.21;
  in.stats.corr_max = 0.21;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kDegraded) << "max";

  in = tracking();
  in.stats.not_converged = 1;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kOk) << "one dropped round is not two";
  in.stats.degenerate = 1;
  EXPECT_EQ(judgeHealth(in, config()).state, Health::kDegraded) << "rejects";
}

// ---- The reported state

TEST(HealthHysteresis, TheFirstVerdictIsReportedWithNothingBeforeIt)
{
  HealthHysteresis h;
  const auto t = h.update(verdict(Health::kNoOdom, "no pair"), 100.0, 5.0);
  ASSERT_TRUE(t);
  EXPECT_FALSE(t->from);
  EXPECT_EQ(t->to, Health::kNoOdom);
  EXPECT_EQ(h.state(), Health::kNoOdom);
  EXPECT_EQ(h.reason(), "no pair");
}

TEST(HealthHysteresis, AWorseStateIsTakenAtOnce)
{
  HealthHysteresis h;
  h.update(verdict(Health::kOk), 100.0, 5.0);
  const auto t = h.update(verdict(Health::kDegraded, "2 rounds dropped"), 130.0, 5.0);
  ASSERT_TRUE(t);
  ASSERT_TRUE(t->from);
  EXPECT_EQ(*t->from, Health::kOk);
  EXPECT_EQ(t->to, Health::kDegraded);
  EXPECT_EQ(t->held, 30.0);
  EXPECT_EQ(h.since(), 130.0);
}

TEST(HealthHysteresis, ABetterStateIsTakenOnlyOnceItHasHeld)
{
  HealthHysteresis h;
  h.update(verdict(Health::kDegraded, "x"), 100.0, 5.0);
  EXPECT_FALSE(h.update(verdict(Health::kOk), 101.0, 5.0));
  EXPECT_FALSE(h.update(verdict(Health::kOk), 105.9, 5.0));
  EXPECT_EQ(h.state(), Health::kDegraded);
  const auto t = h.update(verdict(Health::kOk), 106.0, 5.0);
  ASSERT_TRUE(t);
  EXPECT_EQ(t->to, Health::kOk);
}

// Without the hold, a round sliding out of the window's edge flips the state
// on every evaluation.
TEST(HealthHysteresis, AWindowEdgeDoesNotFlipTheStateEveryRound)
{
  HealthHysteresis h;
  h.update(verdict(Health::kOk), 100.0, 5.0);
  int transitions = 0;
  // OK and DEGRADED alternating every 0.2 s for 20 s.
  for (int i = 0; i < 100; ++i) {
    const Health judged = i % 2 == 0 ? Health::kDegraded : Health::kOk;
    if (h.update(verdict(judged, "edge"), 100.2 + 0.2 * i, 5.0)) ++transitions;
  }
  EXPECT_EQ(transitions, 1) << "into DEGRADED once, and it never holds OK for 5 s";
  EXPECT_EQ(h.state(), Health::kDegraded);
}

TEST(HealthHysteresis, ADifferentBetterStateRestartsTheHold)
{
  HealthHysteresis h;
  h.update(verdict(Health::kLost, "x"), 100.0, 5.0);
  EXPECT_FALSE(h.update(verdict(Health::kDegraded, "y"), 101.0, 5.0));
  EXPECT_FALSE(h.update(verdict(Health::kOk), 104.0, 5.0)) << "OK's own hold starts here";
  EXPECT_FALSE(h.update(verdict(Health::kOk), 108.9, 5.0));
  EXPECT_TRUE(h.update(verdict(Health::kOk), 109.0, 5.0));
}

// A guess arriving and a reset starting are events, not a window edge: logged
// late they would be read as the node having ignored the operator.
TEST(HealthHysteresis, LocalizingAndResettingAreTakenAtOnceEvenThoughTheyAreBetter)
{
  HealthHysteresis h;
  h.update(verdict(Health::kLost, "x"), 100.0, 5.0);
  EXPECT_TRUE(h.update(verdict(Health::kLocalizing, "guess"), 100.2, 5.0));
  h.update(verdict(Health::kLost, "x"), 101.0, 5.0);
  EXPECT_TRUE(h.update(verdict(Health::kResetting, "reset"), 101.2, 5.0));
}

TEST(HealthHysteresis, TheSameStateRefreshesItsReasonWithoutATransition)
{
  HealthHysteresis h;
  h.update(verdict(Health::kDegraded, "2 rounds dropped"), 100.0, 5.0);
  EXPECT_FALSE(h.update(verdict(Health::kDegraded, "3 rounds dropped"), 100.2, 5.0));
  EXPECT_EQ(h.reason(), "3 rounds dropped");
  EXPECT_EQ(h.since(), 100.0);
}
