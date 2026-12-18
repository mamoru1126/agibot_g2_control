#include "g2/core/external_torque.hpp"
#include "g2/core/safety_monitor.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

using namespace g2;

TEST(ExternalTorque, ZeroWhenEffortEqualsGravity) {
  const AppConfig cfg = test::loadDefaultConfig();
  const RobotModel model(test::modelOptions(cfg));
  ExternalTorqueEstimator est(model, 5.0);
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  const Vector7 g = model.armGravity(q);
  for (int i = 0; i < 100; ++i) est.update(q, g, 0.01);
  EXPECT_LT(est.maxAbs(), 1e-9);
}

TEST(ExternalTorque, TracksAppliedTorqueAndBias) {
  const AppConfig cfg = test::loadDefaultConfig();
  const RobotModel model(test::modelOptions(cfg));
  ExternalTorqueEstimator est(model, 5.0);
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  const Vector7 g = model.armGravity(q);
  Vector7 offset = Vector7::Zero();
  offset[1] = 3.0;
  for (int i = 0; i < 50; ++i) est.update(q, g + offset, 0.01);
  est.captureBias();  // sensor offset
  EXPECT_LT(est.maxAbs(), 1e-9);
  Vector7 contact = Vector7::Zero();
  contact[3] = -8.0;
  for (int i = 0; i < 200; ++i) est.update(q, g + offset + contact, 0.01);  // 2 s >> filter time constant
  EXPECT_NEAR(est.value()[3], -8.0, 0.01);
  EXPECT_NEAR(est.value()[1], 0.0, 1e-6);
  est.clearBias();
  EXPECT_NEAR(est.value()[1], 3.0, 1e-6);
}

TEST(SafetyMonitor, ChecksCommandsAndStates) {
  SafetyLimits limits;
  limits.lower = Vector7::Constant(-1.0);
  limits.upper = Vector7::Constant(1.0);
  limits.max_command_step = 0.01;
  limits.max_tracking_error = 0.2;
  limits.contact_torque_threshold = 5.0;
  const SafetyMonitor monitor(limits);
  const Vector7 q = Vector7::Zero();
  EXPECT_FALSE(monitor.checkCommand(Vector7::Constant(0.005), q));
  EXPECT_TRUE(monitor.checkCommand(Vector7::Constant(0.05), q));  // step too large
  Vector7 outside = Vector7::Zero();
  outside[2] = 1.5;
  EXPECT_TRUE(monitor.checkCommand(outside, outside));  // out of limits
  Vector7 nan = Vector7::Zero();
  nan[0] = std::nan("");
  EXPECT_TRUE(monitor.checkCommand(nan, q));
  EXPECT_FALSE(monitor.checkState(q, Vector7::Constant(0.1), Vector7::Zero(), false));
  EXPECT_TRUE(monitor.checkState(q, Vector7::Constant(0.3), Vector7::Zero(), false));  // tracking error
  Vector7 tau = Vector7::Zero();
  tau[4] = 6.0;
  EXPECT_TRUE(monitor.checkState(q, q, tau, false));   // unexpected contact
  EXPECT_FALSE(monitor.checkState(q, q, tau, true));   // contact allowed
}
