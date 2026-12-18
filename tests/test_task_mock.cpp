// End-to-end: the whole task against the in-process simulated G2.
#include "g2/robot/mock_robot.hpp"
#include "g2/task/bread_to_toaster_task.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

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
  opt.fault_time = 12.0;  // during the motion towards the bun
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
