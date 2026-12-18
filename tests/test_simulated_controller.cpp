#include "g2/core/trajectory.hpp"
#include "g2/robot/mock_robot.hpp"
#include "g2/robot/simulated_controller.hpp"

#include "test_utils.hpp"

#include <Eigen/Cholesky>

#include <gtest/gtest.h>

using namespace g2;

namespace {

// Same implicit joint-drive integration as the mock / a PhysX joint drive. Returns the final arm
// position after holding `target` for `duration` seconds.
Vector7 simulateHold(const RobotModel& plant, const SimulatedG2Controller& ctrl, const Eigen::VectorXd& q_ctrl0,
                     Vector7 q, double duration) {
  const double dt = 0.001;
  Vector7 v = Vector7::Zero();
  Eigen::VectorXd qp = plant.neutralConfiguration();
  Eigen::VectorXd qc = q_ctrl0;
  for (double t = 0.0; t < duration; t += dt) {
    ctrl.model().setArm(qc, q);
    const DriveCommand cmd = ctrl.driveCommand(t, qc);
    plant.setArm(qp, q);
    Eigen::VectorXd vf = Eigen::VectorXd::Zero(plant.nv());
    plant.setArmTangent(vf, v);
    const Matrix7 m = plant.armMassMatrix(qp);
    const Vector7 h = plant.armTangent(plant.inverseDynamics(qp, vf, Eigen::VectorXd::Zero(plant.nv())));
    Matrix7 lhs = m;
    lhs.diagonal() += dt * cmd.damping + dt * dt * cmd.stiffness;
    const Vector7 rhs = m * v + dt * (cmd.effort_feedforward + cmd.stiffness.cwiseProduct(cmd.position_target - q) +
                                      cmd.damping.cwiseProduct(cmd.velocity_target) - h);
    v = lhs.ldlt().solve(rhs);
    q += dt * v;
  }
  return q;
}

}  // namespace

TEST(SimulatedController, ClampsImpedanceToGdkRange) {
  const Vector7 kp = SimulatedG2Controller::clampImpedance(Vector7::Constant(1000.0));
  EXPECT_TRUE(kp.isApprox(SimulatedG2Controller::maxImpedance()));
  const Vector7 low = SimulatedG2Controller::clampImpedance(Vector7::Zero());
  EXPECT_TRUE(low.isApprox(SimulatedG2Controller::minImpedance()));
}

TEST(SimulatedController, InterpolatesServoTargets) {
  const AppConfig cfg = test::loadDefaultConfig();
  SimulatedG2Controller ctrl(test::modelOptions(cfg), cfg.sim, cfg.robot.impedance_kp);
  ctrl.reset(Vector7::Zero(), 0.0);
  ctrl.servo(Vector7::Constant(0.012), 0.012, 1.0);
  EXPECT_TRUE(ctrl.reference(1.0).isApprox(Vector7::Zero()));
  EXPECT_NEAR(ctrl.reference(1.006)[0], 0.006, 1e-12);
  EXPECT_NEAR(ctrl.reference(2.0)[0], 0.012, 1e-12);
  const Eigen::VectorXd q = test::initialConfiguration(ctrl.model(), cfg);
  const DriveCommand moving = ctrl.driveCommand(1.006, q);
  EXPECT_NEAR(moving.velocity_target[0], 1.0, 1e-9);  // 0.012 rad over 12 ms
  const DriveCommand done = ctrl.driveCommand(2.0, q);
  EXPECT_NEAR(done.velocity_target.norm(), 0.0, 1e-12);
  EXPECT_TRUE(done.stiffness.isApprox(cfg.robot.impedance_kp));
}

TEST(SimulatedController, EffortAtRestEqualsGravity) {
  const AppConfig cfg = test::loadDefaultConfig();
  SimulatedG2Controller ctrl(test::modelOptions(cfg), cfg.sim, cfg.robot.impedance_kp);
  const Eigen::VectorXd q = test::initialConfiguration(ctrl.model(), cfg);
  const Vector7 qa = ctrl.model().arm(q);
  ctrl.reset(qa, 0.0);
  const DriveCommand cmd = ctrl.driveCommand(0.0, q);
  const Vector7 effort = SimulatedG2Controller::emulatedEffort(cmd, qa, Vector7::Zero());
  EXPECT_NEAR((effort - ctrl.model().armGravity(q)).norm(), 0.0, 1e-12);
}

TEST(SimulatedController, GravityCompensationIncludingPayload) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModelOptions plant_opt = test::modelOptions(cfg);
  plant_opt.keep_joints.assign(leftArmJointNames().begin(), leftArmJointNames().end());
  plant_opt.lock_values = cfg.scene.initial_joints;
  RobotModel plant(plant_opt);
  const double mass = 1.0;
  plant.setPayload(mass, Eigen::Vector3d::Zero());  // 1 kg at the TCP

  SimulatedG2Controller ctrl(test::modelOptions(cfg), cfg.sim, cfg.robot.impedance_kp);
  const Eigen::VectorXd q0 = test::initialConfiguration(ctrl.model(), cfg);
  const Vector7 home = ctrl.model().arm(q0);
  ctrl.reset(home, 0.0);

  // Without payload information the arm sags by about delta_g / kp.
  const Vector7 sag = simulateHold(plant, ctrl, q0, home, 3.0);
  const double sag_err = (sag - home).cwiseAbs().maxCoeff();
  EXPECT_GT(sag_err, 0.005);
  // With SetPayload (centre of mass at the TCP expressed in the flange frame) it holds the pose.
  const Pose flange_T_tcp = ctrl.model().relativePose(q0, "arm_l_end_link", cfg.robot.tcp_frame);
  ctrl.setPayload(mass, flange_T_tcp.translation());
  const Vector7 held = simulateHold(plant, ctrl, q0, home, 3.0);
  EXPECT_LT((held - home).cwiseAbs().maxCoeff(), 1e-4);
}

TEST(MockRobot, HoldsPoseAndTracksJointMoves) {
  const AppConfig cfg = test::loadDefaultConfig();
  MockRobot robot(cfg);
  ASSERT_TRUE(robot.connect(nullptr));
  RobotState s;
  ASSERT_TRUE(robot.readState(s));
  ASSERT_TRUE(s.hasLeftArm());
  const Vector7 home = s.leftArmPosition();
  ASSERT_TRUE(robot.setControlMode(ControlMode::kJointImpedance));
  ASSERT_TRUE(robot.setJointImpedance(cfg.robot.impedance_kp));

  double t = robot.now();
  for (int i = 0; i < 200; ++i) {
    robot.servoLeftArm(home, cfg.robot.servo_control_period);
    t += 0.01;
    robot.sleepUntil(t);
  }
  ASSERT_TRUE(robot.readState(s));
  EXPECT_LT((s.leftArmPosition() - home).cwiseAbs().maxCoeff(), 1e-5);
  EXPECT_GT(s.leftArmEffort().cwiseAbs().maxCoeff(), 1.0);  // torque sensors carry the arm weight

  Vector7 goal = home;
  goal[0] += 0.3;
  goal[3] += 0.25;
  const SampledTrajectory traj = planJointMove(home, goal, JointMoveLimits{}, 0.01);
  double max_err = 0.0;
  for (const auto& q : traj.points) {
    robot.servoLeftArm(q, cfg.robot.servo_control_period);
    t += 0.01;
    robot.sleepUntil(t);
    robot.readState(s);
    max_err = std::max(max_err, (s.leftArmPosition() - q).cwiseAbs().maxCoeff());
  }
  EXPECT_LT(max_err, 0.05);
  for (int i = 0; i < 100; ++i) {
    robot.servoLeftArm(goal, cfg.robot.servo_control_period);
    t += 0.01;
    robot.sleepUntil(t);
  }
  robot.readState(s);
  EXPECT_LT((s.leftArmPosition() - goal).cwiseAbs().maxCoeff(), 1e-3);
}

TEST(MockRobot, GripperMovesAndRendersCameras) {
  const AppConfig cfg = test::loadDefaultConfig();
  MockRobot robot(cfg);
  ASSERT_TRUE(robot.connect(nullptr));
  GripperState g;
  ASSERT_TRUE(robot.readGripper(g));
  EXPECT_NEAR(g.position, cfg.gripper.open_position, 1e-12);
  robot.commandGripper(-0.3, 1.0);
  robot.sleepUntil(robot.now() + 1.0);
  robot.readGripper(g);
  EXPECT_NEAR(g.position, -0.3, 1e-9);

  RgbdFrame head;
  ASSERT_TRUE(robot.captureRgbd(CameraId::kHead, head, 1.0));
  EXPECT_EQ(head.color.cols, cfg.head_camera.width);
  EXPECT_EQ(head.color.rows, cfg.head_camera.height);
  EXPECT_EQ(head.depth.type(), CV_32FC1);
  EXPECT_GT(cv::countNonZero(head.depth > 0.1f), head.depth.total() / 2);
  EXPECT_EQ(robot.cameraMount(CameraId::kHandLeft).parent_frame, "arm_l_end_link");
}
