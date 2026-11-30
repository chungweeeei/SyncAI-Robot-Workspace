// Pose3: the pose arithmetic the node repeats (offset x odometry, the heading
// rule of a planar guess, the angle between two rotations).

#include <gtest/gtest.h>

#include <cmath>

#include "syncai_localizer/localizers/pose3.h"

namespace
{
using M3D = Eigen::Matrix3d;
using V3D = Eigen::Vector3d;

M3D rpy(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, V3D::UnitZ()) * Eigen::AngleAxisd(pitch, V3D::UnitY()) *
          Eigen::AngleAxisd(roll, V3D::UnitX()))
    .toRotationMatrix();
}

double deg(double d)
{
  return d * M_PI / 180.0;
}

// The tilt left once the heading is taken out: what withHeading must keep.
M3D tiltOf(const M3D & r)
{
  return Eigen::AngleAxisd(-yawOf(r), V3D::UnitZ()).toRotationMatrix() * r;
}
}  // namespace

TEST(Pose3, ComposeAppliesTheRightHandPoseFirst)
{
  const Pose3 map_local{rpy(0.0, 0.0, deg(90.0)), V3D(1.0, 2.0, 0.5)};
  const Pose3 local_body{rpy(0.0, 0.0, 0.0), V3D(3.0, 0.0, 0.0)};
  const Pose3 map_body = map_local * local_body;
  // 3 m along local x is 3 m along map y after the 90 deg turn.
  EXPECT_TRUE(map_body.t.isApprox(V3D(1.0, 5.0, 0.5), 1e-12));
  EXPECT_NEAR(map_body.yaw(), deg(90.0), 1e-12);
}

TEST(Pose3, InverseUndoesThePose)
{
  const Pose3 p{rpy(deg(3.0), deg(-14.6), deg(120.0)), V3D(-4.0, 7.5, 1.2)};
  const Pose3 id = p * p.inverse();
  EXPECT_TRUE(id.r.isApprox(M3D::Identity(), 1e-12));
  EXPECT_TRUE(id.t.isZero(1e-12));
}

// The mount pitches the lidar ~14.6 deg, so map_T_body always carries that
// tilt. A guess that names only a heading has to keep it: the same spot hung
// with a flat guess and converged on the first round with the pitch filled in.
TEST(Pose3, WithHeadingTurnsTheYawAndKeepsTheTilt)
{
  const Pose3 cur{rpy(deg(2.0), deg(-14.6), deg(35.0)), V3D(5.0, 0.982, 0.6)};
  for (const double heading : {deg(-170.0), deg(-90.0), 0.0, deg(35.0), deg(179.0)}) {
    const Pose3 turned = cur.withHeading(heading);
    EXPECT_NEAR(std::remainder(turned.yaw() - heading, 2.0 * M_PI), 0.0, 1e-9);
    EXPECT_TRUE(tiltOf(turned.r).isApprox(tiltOf(cur.r), 1e-9)) << "heading " << heading;
    EXPECT_EQ(turned.t, cur.t);
  }
}

TEST(Pose3, OffsetForIsTheOffsetThatPutsTheOdometryAtTheMapPose)
{
  const Pose3 odom{rpy(deg(1.0), deg(-14.0), deg(10.0)), V3D(12.0, -3.0, 0.4)};
  const Pose3 map_body{rpy(deg(1.0), deg(-14.0), deg(-80.0)), V3D(-9.85, -4.55, 0.48)};
  const Pose3 offset = offsetFor(map_body, odom);
  const Pose3 back = offset * odom;
  EXPECT_TRUE(back.r.isApprox(map_body.r, 1e-12));
  EXPECT_TRUE(back.t.isApprox(map_body.t, 1e-12));
}

TEST(Pose3, RotationAngleIsTheAngleBetweenTwoRotations)
{
  const M3D a = rpy(deg(2.0), deg(-14.6), deg(50.0));
  EXPECT_NEAR(rotationAngle(a, a), 0.0, 1e-7);
  // A turn about the vertical on top of a tilted pose is still that turn.
  const M3D b = Eigen::AngleAxisd(deg(20.0), V3D::UnitZ()).toRotationMatrix() * a;
  EXPECT_NEAR(rotationAngle(b, a), deg(20.0), 1e-9);
  EXPECT_NEAR(rotationAngle(a, b), deg(20.0), 1e-9);
}

// What the node does to every registration result before it enters another
// product: a slightly sheared rotation comes back orthonormal and close by.
TEST(Pose3, NormalizedRotationPullsADriftedMatrixBackOntoSO3)
{
  const M3D exact = rpy(deg(2.0), deg(-14.6), deg(50.0));
  M3D drifted = exact;
  drifted(0, 1) += 1e-4;
  drifted *= 1.0002;
  const M3D fixed = normalizedRotation(drifted);
  EXPECT_TRUE((fixed * fixed.transpose()).isApprox(M3D::Identity(), 1e-12));
  EXPECT_NEAR(fixed.determinant(), 1.0, 1e-12);
  EXPECT_LT(rotationAngle(fixed, exact), 1e-3);
}

TEST(Pose3, M4FRoundTripKeepsThePoseToFloatPrecision)
{
  const Pose3 p{rpy(deg(2.0), deg(-14.6), deg(50.0)), V3D(5.0, 0.982, 0.6)};
  const Eigen::Matrix4f T = p.toM4F();
  EXPECT_EQ(T(3, 0), 0.0f);
  EXPECT_EQ(T(3, 3), 1.0f);
  const Pose3 back = Pose3::fromM4F(T);
  EXPECT_TRUE(back.r.isApprox(p.r, 1e-6));
  EXPECT_TRUE(back.t.isApprox(p.t, 1e-6));
}
