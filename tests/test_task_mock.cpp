// End-to-end: the whole task against the in-process simulated G2.
#include "g2/robot/mock_robot.hpp"
#include "g2/task/bread_to_toaster_task.hpp"
#include "g2/task/collision_checker.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <limits>

using namespace g2;

namespace {

void expectSuccess(const MockRobot& robot, const TaskResult& result, const Vector7& home) {
  EXPECT_TRUE(result.success) << stageName(result.stage) << ": " << result.error;
  EXPECT_EQ(result.stage, TaskStage::kDone);
  EXPECT_FALSE(result.holding_bun);
  EXPECT_TRUE(robot.bunOnRack()) << "bun at " << robot.bun().bottom.transpose();
  EXPECT_FALSE(robot.bunAttached());
  for (const auto& c : robot.collisions()) {
    ADD_FAILURE() << "collision " << c.part << " <-> " << c.obstacle << " at " << c.point.transpose() << " (t=" << c.time
                  << ")";
  }
  // Back at the initial pose.
  EXPECT_LT((robot.armPosition() - home).cwiseAbs().maxCoeff(), 0.02);
  // Payload was removed after the release.
  EXPECT_DOUBLE_EQ(robot.payloadMassSetByApp(), 0.0);
}

}  // namespace

TEST(CollisionChecker, DetectsNonAdjacentSelfCollision) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);

  Vector7 home = model.arm(q);
  EXPECT_FALSE(checker.checkSelfCollision(q, home));

  std::mt19937 rng(123);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  const Vector7 lower = model.armLowerLimits();
  const Vector7 upper = model.armUpperLimits();
  bool found = false;
  for (int i = 0; i < 5000 && !found; ++i) {
    Vector7 candidate;
    for (int j = 0; j < kArmDof; ++j) {
      candidate[j] = 0.5 * (lower[j] + upper[j]) + 0.5 * (upper[j] - lower[j]) * unit(rng);
    }
    found = checker.checkSelfCollision(q, candidate).has_value();
  }
  EXPECT_TRUE(found) << "random arm configurations should exercise the non-adjacent self-collision check";
}

TEST(CollisionChecker, RejectsTorsoWristCollisionEvenAtTrajectoryStart) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);
  const Vector7 home = model.arm(q);
  const Vector7 near_torso =
      (Vector7() << 1.95069, -1.51857, -0.976396, -1.68835, 1.5436, 0.638004, 0.618087).finished();

  const auto collision = checker.checkSelfCollision(q, near_torso);
  ASSERT_TRUE(collision);
  EXPECT_NE(collision->find("body_link5"), std::string::npos);
  EXPECT_NE(collision->find("arm_l_link6"), std::string::npos);
  EXPECT_FALSE(checker.checkSelfCollision(q, home));

  SampledTrajectory trajectory;
  trajectory.points = {near_torso, home};
  const auto error = checker.checkTrajectory(trajectory, q);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("自己干渉"), std::string::npos);
  EXPECT_NE(error->find("sample 0"), std::string::npos);

  trajectory.points = {home, near_torso, home};
  const auto intermediate = checker.checkTrajectory(trajectory, q, 3);
  ASSERT_TRUE(intermediate);
  EXPECT_NE(intermediate->find("sample 1"), std::string::npos);
}

TEST(CollisionChecker, DetectsTorsoForearmOverlapBeyondTheWristSphere) {
  AppConfig cfg = test::loadDefaultConfig();
  const Vector7 intersecting =
      (Vector7() << 1.94559624, -1.51755858, -0.9799624, -1.68764468, 1.5343384, 0.63489598, 0.61437848)
          .finished();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);
  EXPECT_FALSE(checker.checkSelfCollision(q, model.arm(q)));
  Eigen::VectorXd intersecting_q = q;
  model.setArm(intersecting_q, intersecting);
  const double wrist_gap =
      (model.framePose(intersecting_q, "body_link5").translation() -
       model.framePose(intersecting_q, "arm_l_link6").translation()).norm() - 0.120 - 0.05235;
  EXPECT_GT(wrist_gap, 0.004);
  const auto collision = checker.checkSelfCollision(q, intersecting);
  ASSERT_TRUE(collision);
  EXPECT_NE(collision->find("body_link5"), std::string::npos);
  EXPECT_NE(collision->find("arm_l_link5"), std::string::npos);

  for (int i = 0; i < kArmDof; ++i) {
    cfg.scene.initial_joints[leftArmJointNames()[static_cast<size_t>(i)]] = intersecting[i];
  }
  MockRobot robot(cfg);
  std::string error;
  ASSERT_TRUE(robot.connect(&error)) << error;
  ASSERT_TRUE(robot.sleepUntil(0.02));
  bool found = false;
  for (const auto& event : robot.collisions()) {
    if (event.part == "body_link5" && event.obstacle == "arm_l_link5 (self)") found = true;
  }
  EXPECT_TRUE(found);
}

TEST(CollisionChecker, RejectsForearmContactBetweenTrajectorySamples) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);
  const Vector7 start =
      (Vector7() << 2.87800149, -1.47359835, -0.16036725, -1.10029943, 0.65177576, 0.49309372, 1.0110153)
          .finished();
  const Vector7 goal =
      (Vector7() << 1.01319099, -1.56151881, -1.79955755, -2.27498993, 2.41690104, 0.77669824, 0.21774166)
          .finished();
  ASSERT_FALSE(checker.checkSelfCollision(q, start));
  ASSERT_FALSE(checker.checkSelfCollision(q, goal));
  SampledTrajectory trajectory;
  trajectory.points = {start, goal};
  const auto error = checker.checkTrajectory(trajectory, q);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("左前腕"), std::string::npos);

  Vector7 nearby = start;
  nearby[0] += 0.001;
  trajectory.points = {start, nearby};
  EXPECT_FALSE(checker.checkTrajectory(trajectory, q));
}

TEST(CollisionChecker, KeepsConservativeRejectionForSeparatedCollisionShapes) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  const Vector7 candidate =
      (Vector7() << 1.0806477196243418, -1.553410400392121, -0.747730901212543,
       -1.6346494312497772, -0.4573452433625089, -0.377339825580707, -0.20317122895846462).finished();
  Eigen::VectorXd proposed = q;
  model.setArm(proposed, candidate);
  // Independently measured URDF collision shapes are separated by 84.92 mm here, but the
  // enclosing boxes overlap. Visual geometry and a route to this pose have not been certified.
  EXPECT_LT(torsoLeftForearmSeparation(model, proposed), 0.0);
  CollisionChecker checker(model, cfg);
  EXPECT_TRUE(checker.checkSelfCollision(q, candidate));
}

TEST(TaskMock, RejectsMissingAndNonFiniteRightArmState) {
  class InvalidStateRobot : public MockRobot {
   public:
    InvalidStateRobot(const AppConfig& cfg, bool missing) : MockRobot(cfg), missing_(missing) {}
    bool readState(RobotState& state) override {
      if (!MockRobot::readState(state)) return false;
      if (missing_) state.joints.erase(rightArmJointNames()[0]);
      else state.joints.at(rightArmJointNames()[0]).position = std::numeric_limits<double>::quiet_NaN();
      return true;
    }
   private:
    bool missing_;
  };
  const AppConfig cfg = test::loadDefaultConfig();
  for (const bool missing : {false, true}) {
    SCOPED_TRACE(missing);
    InvalidStateRobot robot(cfg, missing);
    BreadToToasterTask task(robot, cfg);
    const TaskResult result = task.run();
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.stage, TaskStage::kSetup);
    EXPECT_EQ(robot.servoCommands(), 0);
    EXPECT_NE(result.error.find("joint states"), std::string::npos);
  }
}

TEST(TaskMock, StopsBeforeMovingFromTorsoWristCollision) {
  AppConfig cfg = test::loadDefaultConfig();
  const Vector7 near_torso =
      (Vector7() << 1.95069, -1.51857, -0.976396, -1.68835, 1.5436, 0.638004, 0.618087).finished();
  for (int i = 0; i < kArmDof; ++i) {
    cfg.scene.initial_joints[leftArmJointNames()[static_cast<size_t>(i)]] = near_torso[i];
  }
  MockRobot robot(cfg);
  BreadToToasterTask task(robot, cfg);
  const TaskResult result = task.run();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.stage, TaskStage::kSetup);
  EXPECT_NE(result.error.find("body_link5"), std::string::npos);
  EXPECT_NE(result.error.find("arm_l_link6"), std::string::npos);
  EXPECT_EQ(robot.servoCommands(), 0);
}

TEST(TaskMock, PutsTheBunIntoTheToaster) {
  const AppConfig cfg = test::loadDefaultConfig();
  MockRobot robot(cfg);
  const Vector7 home = robot.armPosition();
  BreadToToasterTask task(robot, cfg);
  const TaskResult result = task.run();
  expectSuccess(robot, result, home);
  ASSERT_TRUE(result.head_detection && result.wrist_detection && result.used_detection);
  const Eigen::Vector2d truth = cfg.scene.bun_xy;
  EXPECT_LT((result.head_detection->center.head<2>() - truth).norm(), 0.005);
  EXPECT_LT((result.wrist_detection->center.head<2>() - truth).norm(), 0.005);
  // Bun centred laterally in the cavity and fully inside it.
  EXPECT_NEAR(robot.bun().bottom.y(), -cfg.toaster.cavity_lateral_offset, 0.01);
  const double front_x = cfg.toaster.base_center.x() - 0.5 * cfg.toaster.body_size.x();
  EXPECT_GT(robot.bun().bottom.x() - 0.5 * cfg.scene.bun_diameter, front_x);
  EXPECT_GT(robot.servoCommands(), 1000);
}

TEST(TaskMock, HandlesDifferentBunPositions) {
  const AppConfig cfg = test::loadDefaultConfig();
  for (const auto& offset : {Eigen::Vector2d(0.08, 0.05), Eigen::Vector2d(-0.06, -0.06), Eigen::Vector2d(-0.1, 0.1),
                             Eigen::Vector2d(0.1, -0.02)}) {
    SCOPED_TRACE(::testing::Message() << "bun offset " << offset.transpose());
    MockRobotOptions opt;
    opt.bun_offset = offset;
    MockRobot robot(cfg, opt);
    const Vector7 home = robot.armPosition();
    BreadToToasterTask task(robot, cfg);
    expectSuccess(robot, task.run(), home);
  }
}

TEST(TaskMock, WorksWithoutWristCamera) {
  const AppConfig cfg = test::loadDefaultConfig();
  MockRobot robot(cfg);
  const Vector7 home = robot.armPosition();
  TaskOptions options;
  options.use_wrist_camera = false;
  BreadToToasterTask task(robot, cfg, options);
  const TaskResult result = task.run();
  expectSuccess(robot, result, home);
  EXPECT_FALSE(result.wrist_detection.has_value());
}

TEST(TaskMock, StopsOnRobotFault) {
  const AppConfig cfg = test::loadDefaultConfig();
  MockRobotOptions opt;
  opt.fault_time = 0.1;  // during initialization, before planning can reject the placement
  MockRobot robot(cfg, opt);
  BreadToToasterTask task(robot, cfg);
  const TaskResult result = task.run();
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.error.find("injected fault"), std::string::npos) << result.error;
  EXPECT_TRUE(robot.collisions().empty());
}

TEST(TaskMock, FailsCleanlyWhenThereIsNoBun) {
  AppConfig cfg = test::loadDefaultConfig();
  MockRobotOptions opt;
  opt.bun_offset = Eigen::Vector2d(5.0, 5.0);  // far outside the camera view
  MockRobot robot(cfg, opt);
  const Vector7 home = robot.armPosition();
  BreadToToasterTask task(robot, cfg);
  const TaskResult result = task.run();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.stage, TaskStage::kDetectHead);
  EXPECT_LT((robot.armPosition() - home).cwiseAbs().maxCoeff(), 1e-3);  // did not move
}
