#include "g2/core/robot_model.hpp"

#include "test_utils.hpp"

#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#include <cmath>
#include <random>

using namespace g2;

namespace {

class RobotModelTest : public ::testing::Test {
 protected:
  void SetUp() override {
    cfg = test::loadDefaultConfig();
    model = std::make_unique<RobotModel>(test::modelOptions(cfg));
  }
  AppConfig cfg;
  std::unique_ptr<RobotModel> model;
};

// Reference values computed with an independent Python URDF forward-kinematics implementation.
TEST_F(RobotModelTest, ForwardKinematicsMatchesReferenceAtHome) {
  // Genie Sim initial pose of the G2.
  Eigen::VectorXd q = model->neutralConfiguration();
  model->setNamed(q, {{"idx03_body_joint3", 0.349066}, {"idx13_head_joint3", 0.35}, {"idx22_arm_l_joint2", -0.785398},
                      {"idx24_arm_l_joint4", -1.308997}, {"idx26_arm_l_joint6", -0.959931}});
  const Pose tcp = model->tcpPose(q);
  EXPECT_NEAR((tcp.translation() - Eigen::Vector3d(0.743977, 0.062996, 1.137199)).norm(), 0.0, 1e-5);
  Eigen::Matrix3d r_ref;
  r_ref << -0.936118, -0.342016, 0.081901, -0.087156, -3e-06, -0.996195, 0.340715, -0.939694, -0.029806;
  EXPECT_NEAR((tcp.linear() - r_ref).norm(), 0.0, 1e-5);
  EXPECT_NEAR((model->framePose(q, "arm_l_end_link").translation() - Eigen::Vector3d(0.732905, 0.197662, 1.141228)).norm(),
              0.0, 1e-5);
  EXPECT_NEAR((model->framePose(q, "head_link3").translation() - Eigen::Vector3d(0.337148, 0.0, 1.5593)).norm(), 0.0,
              1e-5);
}

TEST_F(RobotModelTest, ForwardKinematicsMatchesReferenceWithWaistAndHead) {
  Eigen::VectorXd q = model->neutralConfiguration();
  model->setNamed(q, {{"idx01_body_joint1", -0.2},  {"idx02_body_joint2", 0.4},  {"idx03_body_joint3", 0.2},
                      {"idx05_body_joint5", 0.1},   {"idx11_head_joint1", 0.2},  {"idx13_head_joint3", 0.1},
                      {"idx21_arm_l_joint1", 0.3},  {"idx22_arm_l_joint2", -0.5}, {"idx23_arm_l_joint3", 0.2},
                      {"idx24_arm_l_joint4", -1.0}, {"idx25_arm_l_joint5", 0.4},  {"idx26_arm_l_joint6", 0.3},
                      {"idx27_arm_l_joint7", -0.2}});
  const Pose tcp = model->tcpPose(q);
  EXPECT_NEAR((tcp.translation() - Eigen::Vector3d(0.669301, 0.684017, 0.813394)).norm(), 0.0, 1e-5);
  Eigen::Matrix3d r_ref;
  r_ref << -0.039444, -0.856585, 0.514496, -0.798734, 0.336409, 0.498852, -0.60039, -0.391268, -0.697453;
  EXPECT_NEAR((tcp.linear() - r_ref).norm(), 0.0, 1e-5);
  EXPECT_NEAR((model->framePose(q, "head_link3").translation() - Eigen::Vector3d(0.375133, -0.000411, 1.531729)).norm(),
              0.0, 1e-5);
}

TEST_F(RobotModelTest, InitialArmsPointForwardWithoutCrossing) {
  RobotModelOptions options = test::modelOptions(cfg);
  options.lock_values = cfg.scene.initial_joints;
  RobotModel home_model(options);
  const Eigen::VectorXd q = test::initialConfiguration(home_model, cfg);
  for (const auto& side : {"l", "r"}) {
    SCOPED_TRACE(side);
    const std::string prefix = std::string("arm_") + side;
    const Pose upper_arm = home_model.framePose(q, prefix + "_link3");
    const Pose forearm = home_model.framePose(q, prefix + "_link5");
    const Eigen::Vector3d elbow = home_model.framePose(q, prefix + "_link4").translation();
    const Eigen::Vector3d wrist = home_model.framePose(q, prefix + "_link6").translation();
    const Pose gripper = home_model.framePose(q, std::string("gripper_") + side + "_base_link");
    const double lateral_sign = std::string(side) == "l" ? 1.0 : -1.0;
    EXPECT_LT(std::abs(upper_arm.linear().col(2).dot(forearm.linear().col(2))), 0.01);
    EXPECT_GT((wrist - elbow).normalized().dot(Eigen::Vector3d::UnitX()), 0.99);
    EXPECT_GT(gripper.linear().col(2).dot(Eigen::Vector3d::UnitX()), 0.99);
    EXPECT_GT(lateral_sign * elbow.y(), 0.28);
    EXPECT_GT(lateral_sign * gripper.translation().y(), 0.28);
  }
}

TEST_F(RobotModelTest, KeepsWaistHeadAndBothArms) {
  EXPECT_EQ(model->nq(), 22);
  EXPECT_EQ(model->nv(), 22);
  for (const auto& n : leftArmJointNames()) EXPECT_GE(model->jointIndex(n), 0) << n;
  for (const auto& n : rightArmJointNames()) EXPECT_GE(model->jointIndex(n), 0) << n;
  Eigen::VectorXd q = test::initialConfiguration(*model, cfg);
  for (const auto& name : rightArmJointNames()) {
    EXPECT_DOUBLE_EQ(q[model->jointIndex(name)], cfg.scene.initial_joints.at(name));
  }
  const Vector7 lo = model->armLowerLimits();
  const Vector7 hi = model->armUpperLimits();
  // GDK 4.2.5 reference limits of the left arm
  const Vector7 gdk_hi = (Vector7() << 3.0718, 2.0595, 3.0718, 1.0123, 3.0718, 1.0123, 1.5359).finished();
  EXPECT_NEAR((hi - gdk_hi).cwiseAbs().maxCoeff(), 0.0, 1e-4);
  EXPECT_NEAR(lo[3], -2.4959, 1e-4);
}

TEST_F(RobotModelTest, TcpIsInjectedWhenMissing) {
  const Eigen::VectorXd q = test::initialConfiguration(*model, cfg);
  const Pose expected = model->framePose(q, "gripper_l_base_link") * cfg.robot.tcp_offset;
  EXPECT_TRUE(model->tcpPose(q).isApprox(expected, 1e-9));
  RobotModelOptions bad = test::modelOptions(cfg);
  bad.tcp_frame = "my_tcp";
  bad.tcp_parent_frame = "no_such_link";
  EXPECT_THROW(RobotModel{bad}, std::runtime_error);
}

TEST_F(RobotModelTest, GravityEqualsRneaAtRest) {
  const Eigen::VectorXd q = test::initialConfiguration(*model, cfg);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(model->nv());
  EXPECT_NEAR((model->gravity(q) - model->inverseDynamics(q, zero, zero)).norm(), 0.0, 1e-9);
  // The shoulder carries the weight of the arm.
  EXPECT_GT(model->armGravity(q).cwiseAbs().maxCoeff(), 5.0);
}

TEST_F(RobotModelTest, StaticEquilibriumUnderGravityCompensation) {
  // With tau = g(q) the forward dynamics must give zero acceleration.
  const Eigen::VectorXd q = test::initialConfiguration(*model, cfg);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(model->nv());
  const Eigen::VectorXd acc = model->forwardDynamics(q, zero, model->gravity(q));
  EXPECT_NEAR(acc.norm(), 0.0, 1e-8);
  // Without compensation the arm falls.
  EXPECT_GT(model->forwardDynamics(q, zero, zero).norm(), 1.0);
}

TEST_F(RobotModelTest, JacobianMatchesFiniteDifferences) {
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> uni(-0.8, 0.8);
  Eigen::VectorXd q = test::initialConfiguration(*model, cfg);
  Vector7 qa = model->arm(q);
  for (int i = 0; i < kArmDof; ++i) qa[i] += uni(rng) * 0.3;
  model->setArm(q, qa);
  const Matrix6x7 jac = model->tcpJacobian(q, false);
  const Pose p0 = model->tcpPose(q);
  const double h = 1e-6;
  for (int i = 0; i < kArmDof; ++i) {
    Eigen::VectorXd qp = q;
    Vector7 a = qa;
    a[i] += h;
    model->setArm(qp, a);
    const Pose p1 = model->tcpPose(qp);
    const Eigen::Vector3d dv = (p1.translation() - p0.translation()) / h;
    const Eigen::AngleAxisd aa(p1.linear() * p0.linear().transpose());
    const Eigen::Vector3d dw = aa.axis() * aa.angle() / h;
    EXPECT_NEAR((jac.col(i).head<3>() - dv).norm(), 0.0, 1e-4) << "joint " << i;
    EXPECT_NEAR((jac.col(i).tail<3>() - dw).norm(), 0.0, 1e-4) << "joint " << i;
  }
}

TEST_F(RobotModelTest, MassMatrixIsSymmetricPositiveDefinite) {
  const Eigen::VectorXd q = test::initialConfiguration(*model, cfg);
  const Eigen::MatrixXd m = model->massMatrix(q);
  EXPECT_NEAR((m - m.transpose()).norm(), 0.0, 1e-12);
  EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(m).eigenvalues().minCoeff(), 0.0);
  const Matrix7 ma = model->armMassMatrix(q);
  EXPECT_GT(ma.diagonal().minCoeff(), 0.0);
}

TEST_F(RobotModelTest, PayloadAddsExpectedGravityTorque) {
  const Eigen::VectorXd q = test::initialConfiguration(*model, cfg);
  const Vector7 g0 = model->armGravity(q);
  const double mass = 0.5;
  model->setPayload(mass, Eigen::Vector3d::Zero());  // point-like payload at the TCP
  const Vector7 g1 = model->armGravity(q);
  // dV/dq of m * g * z_tcp: m * 9.81 * (linear z row of the world-aligned Jacobian)
  const Matrix6x7 jac = model->tcpJacobian(q, false);
  const Vector7 expected = mass * 9.81 * jac.row(2).transpose();
  EXPECT_NEAR((g1 - g0 - expected).norm(), 0.0, 1e-6);
  model->clearPayload();
  EXPECT_NEAR((model->armGravity(q) - g0).norm(), 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(model->payloadMass(), 0.0);
}

TEST_F(RobotModelTest, RestrictLimitsIntersects) {
  Vector7 lo = model->armLowerLimits();
  Vector7 hi = model->armUpperLimits();
  model->restrictArmLimits(lo + Vector7::Constant(0.1), hi + Vector7::Constant(1.0));
  EXPECT_NEAR((model->armLowerLimits() - (lo + Vector7::Constant(0.1))).norm(), 0.0, 1e-12);
  EXPECT_NEAR((model->armUpperLimits() - hi).norm(), 0.0, 1e-12);
}

TEST_F(RobotModelTest, WrongConfigurationSizeThrows) {
  EXPECT_THROW(model->tcpPose(Eigen::VectorXd::Zero(3)), std::invalid_argument);
}

}  // namespace
