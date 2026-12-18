#include "g2/core/geometry.hpp"
#include "g2/core/gripper_mapping.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

using namespace g2;

TEST(Geometry, SideGraspRotationIsProperAndOriented) {
  for (double yaw : {-0.6, 0.0, 0.3, 1.0}) {
    for (double pitch : {0.0, 0.1745, 0.3}) {
      const Eigen::Matrix3d r = sideGraspRotation(yaw, pitch);
      EXPECT_NEAR((r.transpose() * r - Eigen::Matrix3d::Identity()).norm(), 0.0, 1e-12);
      EXPECT_NEAR(r.determinant(), 1.0, 1e-12);
      // approach: horizontal direction `yaw`, tilted down by `pitch`
      EXPECT_NEAR(r(2, 2), -std::sin(pitch), 1e-12);
      EXPECT_NEAR(std::atan2(r(1, 2), r(0, 2)), yaw, 1e-9);
      // fingers close horizontally
      EXPECT_NEAR(r(2, 0), 0.0, 1e-12);
      // TCP y points down (wrist camera on -y ends up above the gripper)
      EXPECT_LT(r(2, 1), -0.9);
    }
  }
}

TEST(Geometry, QuaternionFromXyzw) {
  const Eigen::Quaterniond q = quaternionFromXyzw({0.0, 0.0, std::sin(0.25), std::cos(0.25)});
  EXPECT_NEAR(Eigen::AngleAxisd(q).angle(), 0.5, 1e-12);
  EXPECT_THROW(quaternionFromXyzw({1.0, 0.0}), std::invalid_argument);
  EXPECT_THROW(quaternionFromXyzw({0.0, 0.0, 0.0, 0.0}), std::invalid_argument);
}

TEST(Geometry, MinimumJerkProfile) {
  EXPECT_DOUBLE_EQ(minimumJerk(0.0), 0.0);
  EXPECT_DOUBLE_EQ(minimumJerk(1.0), 1.0);
  EXPECT_NEAR(minimumJerk(0.5), 0.5, 1e-12);
  EXPECT_NEAR(minimumJerk(0.3) + minimumJerk(0.7), 1.0, 1e-12);
  // zero slope at both ends
  EXPECT_NEAR((minimumJerk(1e-4) - minimumJerk(0.0)) / 1e-4, 0.0, 1e-5);
  EXPECT_NEAR((minimumJerk(1.0) - minimumJerk(1.0 - 1e-4)) / 1e-4, 0.0, 1e-5);
}

TEST(Geometry, InterpolatePoseEndpointsAndMidpoint) {
  const Pose a = makePose({0.1, 0.2, 0.3}, Eigen::Quaterniond::Identity());
  const Pose b = makePose({0.5, -0.2, 0.7}, Eigen::Quaterniond(Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ())));
  EXPECT_TRUE(interpolatePose(a, b, 0.0).isApprox(a, 1e-12));
  EXPECT_TRUE(interpolatePose(a, b, 1.0).isApprox(b, 1e-12));
  const Pose m = interpolatePose(a, b, 0.5);
  EXPECT_TRUE(m.translation().isApprox(Eigen::Vector3d(0.3, 0.0, 0.5), 1e-12));
  EXPECT_NEAR(rotationAngle(a.linear(), m.linear()), 0.5, 1e-9);
}

TEST(GripperMapping, MatchesTableAndIsInvertible) {
  const AppConfig cfg = test::loadDefaultConfig();
  const GripperMapping map(cfg.gripper);
  EXPECT_NEAR(map.positionToOpening(-0.785), 0.0844, 1e-12);
  EXPECT_NEAR(map.positionToOpening(0.0), 0.0, 1e-12);
  EXPECT_NEAR(map.maxOpening(), 0.0844, 1e-12);
  // monotonic and invertible
  double prev = 1.0;
  for (double p = -0.785; p <= 0.0; p += 0.01) {
    const double w = map.positionToOpening(p);
    EXPECT_LE(w, prev + 1e-12);
    prev = w;
    EXPECT_NEAR(map.openingToPosition(w), p, 1e-9);
  }
  // clamped outside the range
  EXPECT_NEAR(map.openingToPosition(0.2), -0.785, 1e-12);
  EXPECT_NEAR(map.positionToOpening(-2.0), 0.0844, 1e-12);
}
