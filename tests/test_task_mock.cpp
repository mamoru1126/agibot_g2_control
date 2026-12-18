// End-to-end: the whole task against the in-process simulated G2.
#include "g2/robot/mock_robot.hpp"
#include "g2/task/bread_to_toaster_task.hpp"
#include "g2/task/collision_checker.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <utility>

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

namespace {

// Left-arm configurations used by the self-collision tests (joint1..joint7, rad).
const Vector7 kNearTorso =
    (Vector7() << 1.95069, -1.51857, -0.976396, -1.68835, 1.5436, 0.638004, 0.618087).finished();
const Vector7 kForearmIntersecting =
    (Vector7() << 1.94559624, -1.51755858, -0.9799624, -1.68764468, 1.5343384, 0.63489598, 0.61437848).finished();
const Vector7 kForearmSeparated =
    (Vector7() << 1.0806477196243418, -1.553410400392121, -0.747730901212543, -1.6346494312497772,
     -0.4573452433625089, -0.377339825580707, -0.20317122895846462).finished();
// Free (about 31 mm), but the straight joint path from the initial pose sweeps the gripper
// through the waist.
const Vector7 kAcrossTheWaist =
    (Vector7() << 2.03407, -1.24356, 1.03184, -1.4814, -1.91251, 0.768845, -0.000283368).finished();

}  // namespace

TEST(CollisionChecker, RejectsTorsoCollisionEvenAtTrajectoryStart) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);
  const Vector7 home = model.arm(q);

  const auto collision = checker.checkSelfCollision(q, kNearTorso);
  ASSERT_TRUE(collision);
  EXPECT_NE(collision->find("body_link"), std::string::npos) << *collision;
  EXPECT_LT(checker.selfClearance(q, kNearTorso).clearance, 0.0);
  EXPECT_FALSE(checker.checkSelfCollision(q, home));

  SampledTrajectory trajectory;
  trajectory.points = {kNearTorso, home};
  const auto error = checker.checkTrajectory(trajectory, q);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("開始姿勢が自己干渉"), std::string::npos) << *error;

  trajectory.points = {home, kNearTorso, home};
  const auto intermediate = checker.checkTrajectory(trajectory, q, 3);
  ASSERT_TRUE(intermediate);
  EXPECT_NE(intermediate->find("sample 1"), std::string::npos) << *intermediate;
}

TEST(CollisionChecker, MatchesIndependentTorsoForearmMeasurements) {
  // Distances between the torso collision hull (body_link5) and the forearm collision spheres
  // (arm_l_link5) of the URDF, without padding, measured by the independent Python tool
  // scripts/check_torso_forearm_clearance.py (log/2026-12-18-g2-self-collision.md).
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q0 = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);
  const SelfCollisionModel& self = checker.selfModel();
  const double padding = self.spherePadding() + self.hullPadding();
  const std::pair<Vector7, double> cases[] = {
      {model.arm(q0), 233.05}, {kForearmIntersecting, -9.10}, {kForearmSeparated, 84.92}};
  for (const auto& [arm, expected_mm] : cases) {
    SCOPED_TRACE(::testing::Message() << "expected " << expected_mm << " mm");
    Eigen::VectorXd q = q0;
    model.setArm(q, arm);
    bool found = false;
    for (const auto& r : self.pairClearances(q)) {
      if (r.body_a == "arm_l_link5" && r.body_b == "body_link5") {
        EXPECT_NEAR((r.clearance + padding) * 1000.0, expected_mm, 0.05);
        found = true;
      }
    }
    EXPECT_TRUE(found);
  }
}

TEST(CollisionChecker, MockReportsTorsoForearmOverlap) {
  AppConfig cfg = test::loadDefaultConfig();
  for (int i = 0; i < kArmDof; ++i) {
    cfg.scene.initial_joints[leftArmJointNames()[static_cast<size_t>(i)]] = kForearmIntersecting[i];
  }
  MockRobot robot(cfg);
  std::string error;
  ASSERT_TRUE(robot.connect(&error)) << error;
  ASSERT_TRUE(robot.sleepUntil(0.02));
  bool found = false;
  for (const auto& event : robot.collisions()) {
    if (event.obstacle.find("(self)") != std::string::npos &&
        (event.obstacle.find("body_link") != std::string::npos || event.part.find("body_link") != std::string::npos)) {
      found = true;
    }
  }
  EXPECT_TRUE(found);
}

TEST(CollisionChecker, RejectsTorsoContactBetweenTrajectorySamples) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);
  const Vector7 home = model.arm(q);
  ASSERT_FALSE(checker.checkSelfCollision(q, home));
  ASSERT_FALSE(checker.checkSelfCollision(q, kAcrossTheWaist));
  // Only the two end points are sampled: the motion in between must still be checked.
  SampledTrajectory trajectory;
  trajectory.points = {home, kAcrossTheWaist};
  const auto error = checker.checkTrajectory(trajectory, q);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("自己干渉"), std::string::npos) << *error;

  Vector7 nearby = home;
  nearby[0] += 0.001;
  trajectory.points = {home, nearby};
  EXPECT_FALSE(checker.checkTrajectory(trajectory, q));
}

TEST(CollisionChecker, RejectsTheUpperArmEnteringTheTorsoHull) {
  // An earlier plan for the bun offset (-0.1, 0.1) passed this pose, where the upper arm enters the
  // torso collision hull by 1.30 mm: the pair was allowed (unchecked) because its padded shapes
  // always overlap. It is now a contact pair checked on the unpadded shapes.
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);
  Vector7 flipped;
  flipped << -0.311926, 1.61238, 1.39709, -2.0677, 1.25623, -0.0344951, 0.908338;
  const auto collision = checker.checkSelfCollision(q, flipped);
  ASSERT_TRUE(collision);
  EXPECT_NE(collision->find("arm_l_link2 と body_link5 の衝突形状"), std::string::npos) << *collision;
  EXPECT_FALSE(checker.checkSelfCollision(q, model.arm(q)));
}

TEST(CollisionChecker, AcceptsSeparatedCollisionShapes) {
  // The enclosing boxes of the earlier check overlapped here although the collision shapes are
  // 84.92 mm apart; the URDF geometry does not reject this pose.
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  CollisionChecker checker(model, cfg);
  EXPECT_FALSE(checker.checkSelfCollision(q, kForearmSeparated));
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

TEST(TaskMock, StopsBeforeMovingFromTorsoCollision) {
  AppConfig cfg = test::loadDefaultConfig();
  for (int i = 0; i < kArmDof; ++i) {
    cfg.scene.initial_joints[leftArmJointNames()[static_cast<size_t>(i)]] = kNearTorso[i];
  }
  MockRobot robot(cfg);
  BreadToToasterTask task(robot, cfg);
  const TaskResult result = task.run();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.stage, TaskStage::kSetup);
  EXPECT_NE(result.error.find("初期姿勢が自己干渉"), std::string::npos) << result.error;
  EXPECT_NE(result.error.find("body_link"), std::string::npos) << result.error;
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
  // Bun fully inside the cavity (it may be shifted towards the arm side, task.place_lateral_offsets).
  const double cavity_y = cfg.toaster.base_center.y() - cfg.toaster.cavity_lateral_offset;
  EXPECT_LT(std::abs(robot.bun().bottom.y() - cavity_y),
            0.5 * cfg.toaster.cavity_size.y() - 0.5 * cfg.scene.bun_diameter);
  const double front_x = cfg.toaster.base_center.x() - 0.5 * cfg.toaster.body_size.x();
  EXPECT_GT(robot.bun().bottom.x() - 0.5 * cfg.scene.bun_diameter, front_x);
  EXPECT_GT(robot.servoCommands(), 1000);
}

TEST(TaskMock, HandlesDifferentBunPositions) {
  const AppConfig cfg = test::loadDefaultConfig();
  for (const auto& offset : {Eigen::Vector2d(0.08, 0.05), Eigen::Vector2d(-0.06, -0.06), Eigen::Vector2d(0.05, 0.12),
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
  opt.fault_time = 12.0;  // during the motion towards the bun
  MockRobot robot(cfg, opt);
  BreadToToasterTask task(robot, cfg);
  const TaskResult result = task.run();
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.error.find("injected fault"), std::string::npos) << result.error;
  EXPECT_TRUE(robot.collisions().empty());
}

TEST(TaskMock, StopsBeforeMovingWhenNoSafePlanExists) {
  // Bun close to the left shoulder (0.45, 0.40): the only plans found before brought the upper arm
  // into the torso collision hull (arm_l_link2 / body_link5 was not checked). The task must give up
  // in the plan stage without moving.
  const AppConfig cfg = test::loadDefaultConfig();
  MockRobotOptions opt;
  opt.bun_offset = Eigen::Vector2d(-0.1, 0.1);
  MockRobot robot(cfg, opt);
  const Vector7 home = robot.armPosition();
  BreadToToasterTask task(robot, cfg);
  const TaskResult result = task.run();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.stage, TaskStage::kPlan) << stageName(result.stage) << ": " << result.error;
  EXPECT_NE(result.error.find("安全な動作計画が見つかりません"), std::string::npos) << result.error;
  EXPECT_LT((robot.armPosition() - home).cwiseAbs().maxCoeff(), 1e-3);  // did not move
  EXPECT_TRUE(robot.collisions().empty());
  EXPECT_FALSE(robot.bunAttached());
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
