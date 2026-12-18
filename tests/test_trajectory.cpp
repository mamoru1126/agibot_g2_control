#include "g2/core/geometry.hpp"
#include "g2/core/trajectory.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

using namespace g2;

TEST(Trajectory, JointMoveRespectsLimitsAndEndpoints) {
  const Vector7 q0 = Vector7::Zero();
  Vector7 q1;
  q1 << 0.5, -0.3, 0.2, -1.0, 0.1, 0.4, -0.6;
  JointMoveLimits limits;
  limits.max_velocity = 0.6;
  limits.max_acceleration = 1.5;
  const SampledTrajectory t = planJointMove(q0, q1, limits, 0.01);
  ASSERT_GE(t.points.size(), 2u);
  EXPECT_TRUE(t.points.front().isApprox(q0));
  EXPECT_TRUE(t.points.back().isApprox(q1));
  EXPECT_LE(t.maxJointSpeed(), limits.max_velocity * 1.01);
  EXPECT_NEAR(t.duration(), std::ceil(minimumJerkDuration(q0, q1, limits) / 0.01) * 0.01, 1e-9);
  // Starts and ends at rest.
  EXPECT_LT((t.points[1] - t.points[0]).cwiseAbs().maxCoeff() / 0.01, 0.01);
  const size_t n = t.points.size();
  EXPECT_LT((t.points[n - 1] - t.points[n - 2]).cwiseAbs().maxCoeff() / 0.01, 0.01);
  // Acceleration bound (finite differences).
  double acc = 0.0;
  for (size_t i = 1; i + 1 < n; ++i) {
    acc = std::max(acc, ((t.points[i + 1] - 2.0 * t.points[i] + t.points[i - 1]) / 1e-4).cwiseAbs().maxCoeff());
  }
  EXPECT_LE(acc, limits.max_acceleration * 1.05);
}

TEST(Trajectory, MinimumDurationForTinyMoves) {
  JointMoveLimits limits;
  limits.min_duration = 0.5;
  EXPECT_DOUBLE_EQ(minimumJerkDuration(Vector7::Zero(), Vector7::Constant(1e-4), limits), 0.5);
}

TEST(Trajectory, HoldAndAppend) {
  const Vector7 q = Vector7::Constant(0.3);
  SampledTrajectory a = planHold(q, 0.1, 0.01);
  EXPECT_EQ(a.points.size(), 11u);
  const SampledTrajectory b = planJointMove(q, Vector7::Constant(0.4), JointMoveLimits{}, 0.01);
  const size_t na = a.points.size();
  a.append(b);
  EXPECT_EQ(a.points.size(), na + b.points.size() - 1);  // shared point not duplicated
}

TEST(Trajectory, CartesianLineStaysOnTheLine) {
  const AppConfig cfg = test::loadDefaultConfig();
  const RobotModel model(test::modelOptions(cfg));
  const IkSolver ik(model);
  const Eigen::VectorXd q_full = test::initialConfiguration(model, cfg);
  // Start from a grasp-like pose in front of the robot.
  const Pose start_target = makePose({0.50, 0.25, 0.86}, Eigen::Quaterniond(sideGraspRotation(0.3, 0.1745)));
  const IkResult start = ik.solve(start_target, q_full, model.arm(q_full));
  ASSERT_TRUE(start.success);
  Eigen::VectorXd qs = q_full;
  model.setArm(qs, start.q);
  const Pose a = model.tcpPose(qs);
  Pose b = a;
  b.translation() += Eigen::Vector3d(0.0, -0.10, 0.06);
  CartesianMoveOptions options;
  const CartesianPlanResult plan = planCartesianLine(model, ik, q_full, start.q, b, options, 0.01);
  ASSERT_TRUE(plan.success) << plan.error;
  EXPECT_LE(plan.trajectory.maxJointSpeed(), options.limits.max_velocity * 1.02);
  const Eigen::Vector3d dir = (b.translation() - a.translation()).normalized();
  double max_dev = 0.0;
  for (const auto& q : plan.trajectory.points) {
    Eigen::VectorXd qf = q_full;
    model.setArm(qf, q);
    const Eigen::Vector3d p = model.tcpPose(qf).translation() - a.translation();
    max_dev = std::max(max_dev, (p - p.dot(dir) * dir).norm());
    EXPECT_LT(rotationAngle(model.tcpPose(qf).linear(), a.linear()), 2e-3);
  }
  EXPECT_LT(max_dev, 1e-3);
  Eigen::VectorXd qe = q_full;
  model.setArm(qe, plan.trajectory.goal());
  EXPECT_LT((model.tcpPose(qe).translation() - b.translation()).norm(), 1e-3);
}

TEST(Trajectory, CartesianLineFailsOutsideWorkspace) {
  const AppConfig cfg = test::loadDefaultConfig();
  const RobotModel model(test::modelOptions(cfg));
  const IkSolver ik(model);
  const Eigen::VectorXd q_full = test::initialConfiguration(model, cfg);
  const Pose far = makePose({1.6, 0.0, 0.9}, Eigen::Quaterniond::Identity());
  const CartesianPlanResult plan = planCartesianLine(model, ik, q_full, model.arm(q_full), far, {}, 0.01);
  EXPECT_FALSE(plan.success);
  EXPECT_FALSE(plan.error.empty());
}
