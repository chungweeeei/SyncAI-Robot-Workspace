#include "syncai_util/stair_mode.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "syncai_util/geometry_utils.hpp"
#include "syncai_util/node_utils.hpp"
#include "syncai_util/path_height.hpp"

namespace syncai_util
{

using syncai_util::geometry_utils::euclidean_distance;

const std::vector<std::string> & StairMode::runtimeParameters()
{
  static const std::vector<std::string> keys = {"stair_min_rise",          "stair_enter_dist",
                                                "stair_standoff",          "stair_standoff_down",
                                                "stair_exit_behind_dist",  "stair_exit_ahead_dist",
                                                "stair_policy_settle_time"};
  return keys;
}

const std::vector<std::string> & StairMode::startupParameters()
{
  static const std::vector<std::string> keys = {
    "use_stair_mode", "stair_policy_mode", "flat_policy_mode"};
  return keys;
}

bool StairMode::setParameter(const std::string & key, double value)
{
  if (key == "stair_min_rise") {
    params_.min_rise = value;
  } else if (key == "stair_enter_dist") {
    params_.enter_dist = value;
  } else if (key == "stair_standoff") {
    params_.standoff = value;
  } else if (key == "stair_standoff_down") {
    params_.standoff_down = value;
  } else if (key == "stair_exit_behind_dist") {
    params_.exit_behind_dist = value;
  } else if (key == "stair_exit_ahead_dist") {
    params_.exit_ahead_dist = value;
  } else if (key == "stair_policy_settle_time") {
    params_.settle_time = value;
  } else {
    return false;
  }
  return true;
}

void StairMode::initialize(const rclcpp::Node::SharedPtr & node, const std::string & plugin_name)
{
  logger_ = node->get_logger();

  // The windows were set on dp1f_1012's Octo3D paths; the Params struct has
  // the numbers and why.
  declare_parameter_if_not_declared(
    node, plugin_name + ".use_stair_mode", rclcpp::ParameterValue(params_.enabled));
  declare_parameter_if_not_declared(
    node, plugin_name + ".stair_min_rise", rclcpp::ParameterValue(params_.min_rise));
  declare_parameter_if_not_declared(
    node, plugin_name + ".stair_enter_dist", rclcpp::ParameterValue(params_.enter_dist));
  declare_parameter_if_not_declared(
    node, plugin_name + ".stair_standoff", rclcpp::ParameterValue(params_.standoff));
  declare_parameter_if_not_declared(
    node, plugin_name + ".stair_standoff_down", rclcpp::ParameterValue(params_.standoff_down));
  declare_parameter_if_not_declared(
    node, plugin_name + ".stair_exit_behind_dist",
    rclcpp::ParameterValue(params_.exit_behind_dist));
  declare_parameter_if_not_declared(
    node, plugin_name + ".stair_exit_ahead_dist", rclcpp::ParameterValue(params_.exit_ahead_dist));
  declare_parameter_if_not_declared(
    node, plugin_name + ".stair_policy_settle_time", rclcpp::ParameterValue(params_.settle_time));
  declare_parameter_if_not_declared(
    node, plugin_name + ".stair_policy_mode", rclcpp::ParameterValue(params_.stair_policy));
  declare_parameter_if_not_declared(
    node, plugin_name + ".flat_policy_mode", rclcpp::ParameterValue(params_.flat_policy));
  node->get_parameter(plugin_name + ".use_stair_mode", params_.enabled);
  node->get_parameter(plugin_name + ".stair_min_rise", params_.min_rise);
  node->get_parameter(plugin_name + ".stair_enter_dist", params_.enter_dist);
  node->get_parameter(plugin_name + ".stair_standoff", params_.standoff);
  node->get_parameter(plugin_name + ".stair_standoff_down", params_.standoff_down);
  node->get_parameter(plugin_name + ".stair_exit_behind_dist", params_.exit_behind_dist);
  node->get_parameter(plugin_name + ".stair_exit_ahead_dist", params_.exit_ahead_dist);
  node->get_parameter(plugin_name + ".stair_policy_settle_time", params_.settle_time);
  node->get_parameter(plugin_name + ".stair_policy_mode", params_.stair_policy);
  node->get_parameter(plugin_name + ".flat_policy_mode", params_.flat_policy);

  // Relative names: /<robot_id>/set_policy_mode and /<robot_id>/mode, both
  // syncai_driver_manager's. `mode` is published reliable by the Rust driver and
  // best effort by older ones; a best-effort reader takes either.
  policy_client_ = node->create_client<syncai_common::srv::SetPolicyMode>("set_policy_mode");
  mode_sub_ = node->create_subscription<std_msgs::msg::Int32MultiArray>(
    "mode", rclcpp::SensorDataQoS(), [this](const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
      if (!msg->data.empty()) {
        reported_policy_.store(msg->data[0]);
      }
    });
  stair_mode_pub_ = node->create_publisher<std_msgs::msg::Bool>(
    "stair_mode", rclcpp::QoS(1).reliable().transient_local());
  // planner_server's, latched: the crossings of the plan it last made.
  crossings_sub_ = node->create_subscription<std_msgs::msg::String>(
    kPlanCrossingsTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String::SharedPtr msg) {
      PlanCrossings c;
      std::string error;
      if (!fromJson(msg->data, c, error)) {
        RCLCPP_WARN(
          logger_,
          "plan_crossings unreadable (%s): kept the last one, so a plan it was for falls back "
          "to the path's heights alone",
          error.c_str());
        return;
      }
      setCrossings(c);
    });

  send_policy_ = [this](int policy) {
    auto request = std::make_shared<syncai_common::srv::SetPolicyMode::Request>();
    request->mode = static_cast<uint8_t>(policy);
    policy_client_->async_send_request(request);
  };
  service_ready_ = [this]() { return policy_client_->service_is_ready(); };
  publish_ = [this](bool on_stairs) {
    std_msgs::msg::Bool msg;
    msg.data = on_stairs;
    stair_mode_pub_->publish(msg);
  };
  publish();
}

void StairMode::configure(
  const Params & params, SendPolicyFn send_policy, ServiceReadyFn service_ready,
  PublishFn publish_fn)
{
  params_ = params;
  send_policy_ = std::move(send_policy);
  service_ready_ = std::move(service_ready);
  publish_ = std::move(publish_fn);
  publish();
}

void StairMode::setPlan(const nav_msgs::msg::Path & full_plan, size_t plan_first, size_t plan_poses)
{
  full_plan_ = full_plan;
  plan_has_height_ = pathHasHeight(full_plan);
  medianHeights(full_plan_);
  suppressed_said_ = false;
  plan_first_ = plan_first;
  plan_poses_ = plan_poses > 0 ? plan_poses : full_plan.poses.size();
}

void StairMode::setCrossings(const PlanCrossings & crossings)
{
  std::lock_guard<std::mutex> lock(crossings_mutex_);
  recent_crossings_.push_back(crossings);
  while (recent_crossings_.size() > kRecentCrossings) {
    recent_crossings_.pop_front();
  }
}

const PlanCrossings * StairMode::crossingsForPlan() const
{
  // The planner's plan, not the leg: a leg keeps the plan's stamp
  // (path_cusps.hpp) and setPlan() was told the plan's count.
  for (auto it = recent_crossings_.rbegin(); it != recent_crossings_.rend(); ++it) {
    if (it->isFor(full_plan_.header.stamp.sec, full_plan_.header.stamp.nanosec, plan_poses_)) {
      return &*it;
    }
  }
  return nullptr;
}

bool StairMode::spanOnLeg(const PlanCrossing & c, size_t & first, size_t & last) const
{
  if (full_plan_.poses.empty()) {
    return false;
  }
  const size_t leg_last = plan_first_ + full_plan_.poses.size() - 1;
  if (c.last < plan_first_ || c.first > leg_last) {
    return false;  // wholly on another leg
  }
  first = c.first > plan_first_ ? c.first - plan_first_ : 0;
  last = std::min(c.last, leg_last) - plan_first_;
  return true;
}

bool StairMode::plannerStairs(std::vector<std::pair<size_t, size_t>> & spans) const
{
  spans.clear();
  std::lock_guard<std::mutex> lock(crossings_mutex_);
  const PlanCrossings * word = crossingsForPlan();
  if (!word) {
    return false;
  }
  for (const PlanCrossing & c : word->crossings) {
    size_t first, last;
    if (c.stair_gait && spanOnLeg(c, first, last)) {
      spans.emplace_back(first, last);
    }
  }
  return true;
}

bool StairMode::plannerSlow(std::vector<PlanCrossing> & spans) const
{
  spans.clear();
  std::lock_guard<std::mutex> lock(crossings_mutex_);
  const PlanCrossings * word = crossingsForPlan();
  if (!word) {
    return false;
  }
  for (const PlanCrossing & c : word->crossings) {
    size_t first, last;
    if (c.slow && spanOnLeg(c, first, last)) {
      spans.push_back(c);
      spans.back().first = first;
      spans.back().last = last;
    }
  }
  return true;
}

size_t StairMode::indexAhead(const nav_msgs::msg::Path & path, size_t idx, double dist)
{
  const auto & P = path.poses;
  double d = 0.0;
  size_t k = idx;
  while (k + 1 < P.size()) {
    d += std::hypot(
      P[k + 1].pose.position.x - P[k].pose.position.x,
      P[k + 1].pose.position.y - P[k].pose.position.y);
    if (d > dist) {
      break;
    }
    ++k;
  }
  return k;
}

size_t StairMode::indexBehind(const nav_msgs::msg::Path & path, size_t idx, double dist)
{
  const auto & P = path.poses;
  double d = 0.0;
  size_t k = std::min(idx, P.empty() ? size_t{0} : P.size() - 1);
  while (k > 0) {
    d += std::hypot(
      P[k].pose.position.x - P[k - 1].pose.position.x,
      P[k].pose.position.y - P[k - 1].pose.position.y);
    if (d > dist) {
      break;
    }
    --k;
  }
  return k;
}

void StairMode::medianHeights(nav_msgs::msg::Path & path)
{
  auto & P = path.poses;
  if (P.size() < 3) {
    return;
  }
  // From the raw heights, not the ones already filtered on this pass.
  std::vector<double> z(P.size());
  for (size_t i = 0; i < P.size(); ++i) {
    z[i] = P[i].pose.position.z;
  }
  for (size_t i = 1; i + 1 < P.size(); ++i) {
    P[i].pose.position.z =
      std::max(std::min(z[i - 1], z[i]), std::min(std::max(z[i - 1], z[i]), z[i + 1]));
  }
}

StairMode::Decision StairMode::update(
  const rclcpp::Time & now, size_t remaining_poses, double stop_dist, double body_reach)
{
  (void)now;
  Decision d;
  if (!params_.enabled) {
    return d;
  }

  // A change of mode is made standing still. The controller brakes (its
  // acceleration clamps shape it), the policy goes out once the robot is
  // commanded to a stop (standing()), and it stands for settle_time before
  // moving off under the new one. A transition whose policy has not gone out
  // yet is dropped if the plan stops asking for it (a replan round the
  // stairs); once sent, it completes.
  // Off the stairs the window is looked for past the controller's stopping
  // distance. While an entry brakes, that figure falls with the speed, and
  // near the end of the brake faster than the distance still to go; with the
  // window sliding back off the stair the entry would be dropped (its policy
  // is not sent before the robot stands) and the robot drive on. So an entry
  // keeps the lead it started with. And the lead is never shorter than the
  // footprint's reach (2026-10-22; the header has the robot01 stall): a
  // controller that stops on its own at a stair's lethal cells takes its
  // stopping distance to 0 with it, and the window must still reach the
  // flight from the body's front edge. The standoff (2026-10-22) goes on top
  // of the stopping distance: it is where the robot is to stand once braked.
  //
  // Which standoff (2026-11-25): stair_standoff_down when the stair ahead
  // goes down, read on the plan out to the farther of the two leads plus the
  // window, so the choice is made before either window could hold the drop.
  // Only off the stairs: on them the lead is not what decides the exit.
  double standoff = params_.standoff;
  if (!on_stairs_ && params_.standoff_down >= 0.0) {
    const double look =
      stop_dist + std::max(params_.standoff, params_.standoff_down) + params_.enter_dist;
    if (slopeAhead(remaining_poses, look) < 0) {
      standoff = params_.standoff_down;
    }
  }
  const double lead = std::max(
    {stop_dist + standoff, body_reach, transition_ == Transition::Entering ? entry_lead_ : 0.0,
     0.0});
  const bool want = wantStairs(remaining_poses, lead);
  if (transition_ == Transition::None && want != on_stairs_) {
    int target = -1;
    if (want) {
      // Back to what flat_policy names, else to what the controller reported
      // before the switch; with neither known, leaving the stairs keeps the
      // stair policy rather than guessing an index.
      const int reported = reported_policy_.load();
      restore_policy_ = params_.flat_policy >= 0 ? params_.flat_policy : reported;
      // Already on it (the controller says so): no stop, nothing to send.
      target = reported == params_.stair_policy ? -1 : params_.stair_policy;
    } else {
      target = restore_policy_;
    }
    if (target < 0 || (!want && target == params_.stair_policy)) {
      // Nothing to switch: the controller changes speed and carrot only,
      // without stopping.
      on_stairs_ = want;
      publish();
      RCLCPP_INFO(logger_, "%s stair mode (no policy switch)", want ? "Entering" : "Leaving");
    } else {
      if (want && !(service_ready_ ? service_ready_() : true)) {
        // set_policy_mode is the only thing that puts the gait controller on
        // its stair policy; climbing on the level-ground one is not what this
        // mode promises. Fail the cycle; the server stops the robot.
        d.refuse =
          "Stairs ahead but set_policy_mode is unavailable; not climbing without the stair "
          "policy";
        return d;
      }
      transition_ = want ? Transition::Entering : Transition::Leaving;
      policy_sent_ = false;
      entry_lead_ = lead;
      RCLCPP_INFO(
        logger_, "%s stair mode: stopping to switch the policy to %d",
        want ? "Entering" : "Leaving", target);
    }
  }
  if (transition_ != Transition::None) {
    const bool entering = transition_ == Transition::Entering;
    if (!policy_sent_ && want != entering) {
      transition_ = Transition::None;
    } else {
      d.hold = true;
      d.leaving = !entering;
    }
  }
  d.on_stairs = on_stairs_;
  return d;
}

int StairMode::slopeAhead(
  const nav_msgs::msg::Path & path, size_t idx, double min_rise, double max_look)
{
  const auto & P = path.poses;
  if (idx >= P.size()) {
    return 0;
  }
  const double z0 = P[idx].pose.position.z;
  double d = 0.0;
  for (size_t k = idx; k + 1 < P.size() && d <= max_look; ++k) {
    d += euclidean_distance(P[k].pose, P[k + 1].pose);
    const double dz = P[k + 1].pose.position.z - z0;
    if (std::fabs(dz) >= min_rise) {
      return dz > 0.0 ? 1 : -1;
    }
  }
  return 0;
}

int StairMode::slopeAhead(size_t remaining_poses, double max_look) const
{
  if (!plan_has_height_ || full_plan_.poses.size() < remaining_poses) {
    return 0;
  }
  return slopeAhead(
    full_plan_, full_plan_.poses.size() - remaining_poses, params_.min_rise, max_look);
}

void StairMode::standing(const rclcpp::Time & now)
{
  if (transition_ == Transition::None) {
    return;
  }
  const bool entering = transition_ == Transition::Entering;
  if (!policy_sent_) {
    sendPolicy(entering ? params_.stair_policy : restore_policy_);
    policy_sent_ = true;
    settle_until_ = now + rclcpp::Duration::from_seconds(params_.settle_time);
  } else if (resettle_) {
    // A reset() interrupted the settle (reset() has why): the robot is
    // standing again, so the full settle_time starts over from here.
    resettle_ = false;
    settle_until_ = now + rclcpp::Duration::from_seconds(params_.settle_time);
    RCLCPP_INFO(
      logger_, "%s stair mode: standing again after a reset; settling %.1f s from now",
      entering ? "Entering" : "Leaving", params_.settle_time);
  } else if (now >= settle_until_) {
    on_stairs_ = entering;
    transition_ = Transition::None;
    publish();
    RCLCPP_INFO(logger_, "%s stair mode: policy settled", entering ? "In" : "Out of");
  }
}

void StairMode::reset()
{
  // A switch whose policy went out stays pending and settles again in full
  // once the robot next stands (2026-11). It used to count as done here, but
  // reset() is not only a new goal: the controller server resets the plugin
  // mid-goal on a missing robot pose and while the local costmap is stale
  // (waitForCurrentCostmap), and either can land inside the settle. A
  // Point-LIO stall of a second at the stair's foot then marked the robot on
  // stairs a moment after HIMLOCO was sent, and it climbed the moment the
  // cloud came back, on a policy that had not settled. Kept pending, the next
  // cycle holds (update()), the controller brakes and reports standing(), and
  // settle_time runs from there; for a new goal the policy is the gait
  // controller's either way, so it settles before the new plan is judged.
  if (transition_ != Transition::None && policy_sent_) {
    resettle_ = true;
    return;
  }
  transition_ = Transition::None;
  policy_sent_ = false;
}

double StairMode::stairRise(
  const nav_msgs::msg::Path & path, size_t idx, double behind, double ahead)
{
  const auto & poses = path.poses;
  if (idx >= poses.size()) {
    return 0.0;
  }
  double lo = poses[idx].pose.position.z;
  double hi = lo;
  double d = 0.0;
  for (size_t k = idx; k > 0 && d <= behind; --k) {
    d += euclidean_distance(poses[k].pose, poses[k - 1].pose);
    if (d <= behind) {
      lo = std::min(lo, poses[k - 1].pose.position.z);
      hi = std::max(hi, poses[k - 1].pose.position.z);
    }
  }
  d = 0.0;
  for (size_t k = idx; k + 1 < poses.size() && d <= ahead; ++k) {
    d += euclidean_distance(poses[k].pose, poses[k + 1].pose);
    if (d <= ahead) {
      lo = std::min(lo, poses[k + 1].pose.position.z);
      hi = std::max(hi, poses[k + 1].pose.position.z);
    }
  }
  return hi - lo;
}

double StairMode::stairRiseAhead(
  const nav_msgs::msg::Path & path, size_t idx, double lead, double ahead)
{
  double rise = stairRise(path, idx, 0.0, ahead);
  double d = 0.0;
  for (size_t k = idx; k + 1 < path.poses.size(); ++k) {
    d += euclidean_distance(path.poses[k].pose, path.poses[k + 1].pose);
    if (d > lead) {
      break;
    }
    rise = std::max(rise, stairRise(path, k + 1, 0.0, ahead));
  }
  return rise;
}

double StairMode::bodyReach(const std::vector<geometry_msgs::msg::Point> & footprint)
{
  double reach = 0.0;
  for (const auto & p : footprint) {
    reach = std::max(reach, std::fabs(p.x));
  }
  return reach;
}

bool StairMode::wantStairs(size_t remaining_poses, double lead) const
{
  // A level path (every 2D planner) never asks for stairs, which also takes a
  // robot left in stair mode by a cancelled goal back out on the next one.
  if (!plan_has_height_ || full_plan_.poses.size() < remaining_poses) {
    return false;
  }
  // The controller pruned everything before the pose nearest the robot.
  const size_t idx = full_plan_.poses.size() - remaining_poses;
  double rise = 0.0;
  size_t lo = idx, hi = idx;
  if (!on_stairs_) {
    rise = stairRiseAhead(full_plan_, idx, lead, params_.enter_dist);
    hi = indexAhead(full_plan_, idx, lead + params_.enter_dist);
  } else {
    rise = stairRise(full_plan_, idx, params_.exit_behind_dist, params_.exit_ahead_dist);
    lo = indexBehind(full_plan_, idx, params_.exit_behind_dist);
    hi = indexAhead(full_plan_, idx, params_.exit_ahead_dist);
  }
  if (rise < params_.min_rise) {
    return false;
  }
  // The planner's word gates it (see the class comment): the rise counts
  // only where the window meets a stretch it lays in the stair gait.
  std::vector<std::pair<size_t, size_t>> spans;
  if (!plannerStairs(spans)) {
    return true;  // no word for this plan: the heights alone, as before
  }
  for (const auto & s : spans) {
    if (s.first <= hi && s.second >= lo) {
      return true;
    }
  }
  if (!suppressed_said_) {
    suppressed_said_ = true;
    RCLCPP_INFO(
      logger_,
      "Path rises %.2f m (stair_min_rise %.2f) within poses %zu..%zu, but the planner lays no "
      "stair there (%zu stair crossings on this plan): %s in the flat gait",
      rise, params_.min_rise, lo, hi, spans.size(), on_stairs_ ? "leaving stairs" : "walked");
  }
  return false;
}

void StairMode::sendPolicy(int policy)
{
  if (policy < 0 || policy > 255) {
    return;
  }
  if (service_ready_ && !service_ready_()) {
    // Only reachable on the way off the stairs (entering checks first): the
    // robot walks on under the stair policy, which is the safer of the two to
    // be left in.
    RCLCPP_WARN(
      logger_, "set_policy_mode unavailable; policy %d not sent, staying on the current one",
      policy);
    return;
  }
  if (send_policy_) {
    send_policy_(policy);
  }
  RCLCPP_INFO(logger_, "set_policy_mode %d sent", policy);
}

void StairMode::publish()
{
  if (publish_) {
    publish_(on_stairs_);
  }
}

bool StairMode::findCorner(
  const nav_msgs::msg::Path & path, double min_turn, double window, size_t & index,
  double & heading_after)
{
  const auto & P = path.poses;
  const size_t n = P.size();
  if (n < 3) {
    return false;
  }
  // The heading from pose i over `window` metres of path, forward (dir > 0)
  // or back; false when there is less than half a window of path that way.
  const auto heading = [&](size_t i, int dir, double & h) {
    double d = 0.0;
    size_t k = i;
    while ((dir > 0 && k + 1 < n) || (dir < 0 && k > 0)) {
      const size_t nk = dir > 0 ? k + 1 : k - 1;
      d += euclidean_distance(P[k].pose, P[nk].pose);
      k = nk;
      if (d >= window) {
        break;
      }
    }
    if (k == i || d < window / 2) {
      return false;
    }
    const auto & a = dir > 0 ? P[i].pose.position : P[k].pose.position;
    const auto & b = dir > 0 ? P[k].pose.position : P[i].pose.position;
    h = std::atan2(b.y - a.y, b.x - a.x);
    return true;
  };
  bool in_bend = false;
  double sharpest = 0.0;
  for (size_t i = 1; i + 1 < n; ++i) {
    double hb, ha;
    if (!heading(i, -1, hb) || !heading(i, 1, ha)) {
      continue;
    }
    const double turn = std::fabs(std::remainder(ha - hb, 2.0 * M_PI));
    if (turn > min_turn) {
      if (!in_bend || turn > sharpest) {
        sharpest = turn;
        index = i;
        heading_after = ha;
      }
      in_bend = true;
    } else if (in_bend) {
      break;  // the first bend only
    }
  }
  return in_bend;
}

}  // namespace syncai_util
