#include "syncai_localizer/localizers/health_judge.h"

#include <algorithm>

#include "syncai_localizer/localizers/str_format.h"

const char * healthName(Health h)
{
  switch (h) {
    case Health::kNoMap:
      return "NO_MAP";
    case Health::kNoOdom:
      return "NO_ODOM";
    case Health::kResetting:
      return "RESETTING";
    case Health::kLocalizing:
      return "LOCALIZING";
    case Health::kUnlocalized:
      return "UNLOCALIZED";
    case Health::kLost:
      return "LOST";
    case Health::kDegraded:
      return "DEGRADED";
    case Health::kOk:
      return "OK";
  }
  return "?";
}

int healthSeverity(Health h)
{
  switch (h) {
    case Health::kOk:
      return 0;
    case Health::kLocalizing:
    case Health::kResetting:
      return 1;
    case Health::kDegraded:
      return 2;
    case Health::kUnlocalized:
    case Health::kNoMap:
      return 3;
    case Health::kLost:
    case Health::kNoOdom:
      return 4;
  }
  return 4;
}

bool healthIsWarning(Health h)
{
  return h != Health::kOk && h != Health::kLocalizing && h != Health::kResetting;
}

WindowStats summarizeWindow(const std::deque<HealthRound> & rounds)
{
  WindowStats s;
  for (const HealthRound & r : rounds) {
    if (r.outcome == RoundOutcome::kAccepted) s.last_accepted = r.time;
    if (r.guess) {
      ++s.guess_rounds;
      continue;
    }
    switch (r.outcome) {
      case RoundOutcome::kAccepted:
        ++s.accepted;
        ++s.inl_n;
        s.inl_sum += r.inlier_ratio;
        s.inl_min = std::min(s.inl_min, r.inlier_ratio);
        s.fit_max = std::max(s.fit_max, r.fitness);
        if (r.has_corr) {
          ++s.corr_n;
          s.corr_sum += r.corr_t;
          s.corr_max = std::max(s.corr_max, r.corr_t);
          s.corr_r_max = std::max(s.corr_r_max, r.corr_r);
        }
        break;
      case RoundOutcome::kNotConverged:
        ++s.not_converged;
        break;
      case RoundOutcome::kLowInliers:
        ++s.low_inliers;
        break;
      case RoundOutcome::kDegenerate:
        ++s.degenerate;
        break;
      case RoundOutcome::kJumpRejected:
        ++s.jump_rejected;
        break;
      case RoundOutcome::kSuperseded:
        // Never recorded: the round's result was dropped with it.
        break;
    }
  }
  return s;
}

HealthVerdict judgeHealth(const HealthInputs & in, const HealthConfig & cfg)
{
  HealthVerdict out;
  std::string & why = out.why;
  auto add = [&why](const std::string & s) { why += (why.empty() ? "" : "; ") + s; };
  const WindowStats & st = in.stats;
  const bool lio_fast = in.lio_max > cfg.max_lio_speed;
  const bool streak_lost = in.not_converged_streak >= cfg.lost_after_rounds;
  if (!in.map_loaded) {
    out.state = Health::kNoMap;
    add("no map loaded; the identity map -> local_frame is broadcast until relocalize loads one");
  } else if (in.resetting) {
    out.state = Health::kResetting;
    add("reset_odometry is restarting Point-LIO; no registration until it is back");
  } else if (!in.received || in.since_last_pair > cfg.odom_timeout) {
    out.state = Health::kNoOdom;
    add(
      in.received ? strFormat(
                      "no cloud + odom pair for %.1f s (> health.odom_timeout %.1f s)",
                      in.since_last_pair, cfg.odom_timeout)
                  : std::string("no cloud + odom pair received yet"));
    add("is " + in.odom_topic + " / " + in.cloud_topic + " publishing?");
  } else if (lio_fast) {
    // Ahead of a pending guess: a guess registered against a diverging
    // Point-LIO does not hold, and this is the state reset_odometry is for.
    out.state = Health::kLost;
    add(strFormat(
      "Point-LIO moved at up to %.2f m/s in the last %.0f s (> health.max_lio_speed %.2f): "
      "diverging? reset_odometry with the robot standing still",
      in.lio_max, cfg.window, cfg.max_lio_speed));
    if (streak_lost) {
      add(strFormat("%d rounds in a row did not converge", in.not_converged_streak));
    }
  } else if (in.guess_pending) {
    out.state = Health::kLocalizing;
    add(strFormat(
      "a guess is pending (relocalize / initialpose / boot pose / auto_localize / "
      "reset_odometry); %d guess rounds in the last %.0f s",
      st.guess_rounds, cfg.window));
  } else if (streak_lost) {
    out.state = Health::kLost;
    add(strFormat(
      "%d rounds in a row did not converge (>= lost_backoff.after_rounds %d); relocalize, or "
      "auto_localize if the robot was carried",
      in.not_converged_streak, cfg.lost_after_rounds));
  } else if (!in.established) {
    out.state = Health::kUnlocalized;
    add(
      "tracking, but no guess has converged on map '" + in.map +
      "' since it was loaded: the pose may be in the wrong place -- set an initial pose");
  } else {
    const double corr_mean = st.corrMean();
    if (st.corr_n > 0 && corr_mean > cfg.degraded_mean_corr) {
      add(strFormat(
        "correction mean %.1f cm over %d rounds (> health.degraded_mean_correction %.1f cm)",
        corr_mean * 100.0, st.corr_n, cfg.degraded_mean_corr * 100.0));
    }
    if (st.corr_n > 0 && st.corr_max > cfg.degraded_max_corr) {
      add(strFormat(
        "correction max %.1f cm (> health.degraded_max_correction %.1f cm)", st.corr_max * 100.0,
        cfg.degraded_max_corr * 100.0));
    }
    if (st.rejects() >= cfg.degraded_rejects) {
      add(strFormat(
        "%d rounds dropped (not converged %d, low inliers %d, degenerate %d, jump rejected %d; "
        ">= health.degraded_rejects %d)",
        st.rejects(), st.not_converged, st.low_inliers, st.degenerate, st.jump_rejected,
        cfg.degraded_rejects));
    }
    out.state = why.empty() ? Health::kOk : Health::kDegraded;
  }
  return out;
}

std::optional<HealthHysteresis::Transition> HealthHysteresis::update(
  const HealthVerdict & judged, double now, double recover_sec)
{
  const Health state = judged.state;
  bool switch_now = false;
  if (!m_reported) {
    switch_now = true;
  } else if (state == m_state) {
    m_candidate.reset();
    m_reason = judged.why;
  } else if (
    healthSeverity(state) >= healthSeverity(m_state) || state == Health::kLocalizing ||
    state == Health::kResetting) {
    switch_now = true;
  } else {
    if (!m_candidate || m_candidate->state != state) m_candidate = Candidate{state, now};
    switch_now = now - m_candidate->since >= recover_sec;
  }
  if (!switch_now) return std::nullopt;

  Transition t;
  if (m_reported) t.from = m_state;
  t.to = state;
  t.held = now - m_since;
  m_reported = true;
  m_state = state;
  m_since = now;
  m_reason = judged.why;
  m_candidate.reset();
  return t;
}
