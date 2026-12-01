#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

// A rigid transform as the node carries it, a_T_b: rotation and translation in
// double. Header-only, no ROS; in the global namespace like the rest of
// localizers/.
//
// Nothing here normalises a rotation unless asked to (normalizedRotation), and
// each expression is written the way the node wrote it before this type
// existed. A registration result goes through float and back every round, so
// where a rotation is pulled back onto SO(3) and in which order two products
// are taken is visible in the `loc:` lines replays are compared on.

inline double yawOf(const Eigen::Matrix3d & r)
{
  return std::atan2(r(1, 0), r(0, 0));
}

// Angle of the rotation that takes `b` to `a`, via the trace.
inline double rotationAngle(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  const Eigen::Matrix3d dr = a * b.transpose();
  return std::acos(std::clamp((dr.trace() - 1.0) * 0.5, -1.0, 1.0));
}

// `r` pulled back onto SO(3): a chain of float products drifts off it, and the
// quaternion it is broadcast as drifts with it.
inline Eigen::Matrix3d normalizedRotation(const Eigen::Matrix3d & r)
{
  return Eigen::Quaterniond(r).normalized().toRotationMatrix();
}

struct Pose3
{
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();

  // a_T_c = a_T_b * b_T_c
  Pose3 operator*(const Pose3 & b) const { return {r * b.r, r * b.t + t}; }

  Pose3 inverse() const
  {
    const Eigen::Matrix3d rt = r.transpose();
    return {rt, -(rt * t)};
  }

  double yaw() const { return yawOf(r); }

  // The same pose turned about the vertical to face `heading`, roll and pitch
  // kept. How every guess that names only x / y / yaw is built: the lidar
  // mount is tilted, so map_T_body always carries that tilt, and a flat guess
  // puts far points beyond the rough stage's reach and never converges.
  Pose3 withHeading(double heading) const
  {
    return {Eigen::AngleAxisd(heading - yaw(), Eigen::Vector3d::UnitZ()).toRotationMatrix() * r, t};
  }

  static Pose3 fromM4F(const Eigen::Matrix4f & T)
  {
    return {T.block<3, 3>(0, 0).cast<double>(), T.block<3, 1>(0, 3).cast<double>()};
  }

  Eigen::Matrix4f toM4F() const
  {
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = r.cast<float>();
    T.block<3, 1>(0, 3) = t.cast<float>();
    return T;
  }
};

// The parked backstop's EMA: `alpha` of the way from `last` to `cand`, rotation by slerp, both
// ends and the result normalised. Eigen's slerp and toRotationMatrix() assume unit quaternions;
// fed back every round without these normalisations, a rounding skew grows exponentially for
// offset yaws near +/-105 deg (README, "The motion gate").
inline Pose3 blendOffset(const Pose3 & last, const Pose3 & cand, double alpha)
{
  const Eigen::Quaterniond from = Eigen::Quaterniond(last.r).normalized();
  const Eigen::Quaterniond to = Eigen::Quaterniond(cand.r).normalized();
  return {
    from.slerp(alpha, to).normalized().toRotationMatrix(), (1.0 - alpha) * last.t + alpha * cand.t};
}

// map_T_local from the body's pose in the map and in the local (odom) frame:
// the offset that puts `odom` at `map_body`. Written out rather than as
// map_body * odom.inverse(), which takes the products in another order.
inline Pose3 offsetFor(const Pose3 & map_body, const Pose3 & odom)
{
  Pose3 offset;
  offset.r = map_body.r * odom.r.transpose();
  offset.t = map_body.t - offset.r * odom.t;
  return offset;
}
