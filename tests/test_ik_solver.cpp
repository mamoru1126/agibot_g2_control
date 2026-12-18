#include "g2/core/geometry.hpp"
#include "g2/core/ik_solver.hpp"
#include "g2/perception/grasp_planner.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <random>

using namespace g2;

namespace {

class IkTest : public ::testing::Test {
 protected:
  void SetUp() override {
    cfg = test::loadDefaultConfig();
    model = std::make_unique<RobotModel>(test::modelOptions(cfg));
    ik = std::make_unique<IkSolver>(*model);
    q_full = test::initialConfiguration(*model, cfg);
    home = model->arm(q_full);
  }
  AppConfig cfg;
  std::unique_ptr<RobotModel> model;
  std::unique_ptr<IkSolver> ik;
  Eigen::VectorXd q_full;
  Vector7 home;
};

TEST_F(IkTest, ReachesRandomReachablePoses) {
  std::mt19937 rng(42);
  const Vector7 lo = ik->lowerBound();
  const Vector7 hi = ik->upperBound();
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  int success = 0;
  const int trials = 40;
  for (int t = 0; t < trials; ++t) {
    Vector7 q;
    for (int i = 0; i < kArmDof; ++i) q[i] = lo[i] + (0.15 + 0.7 * uni(rng)) * (hi[i] - lo[i]);
    Eigen::VectorXd qf = q_full;
    model->setArm(qf, q);
    const Pose target = model->tcpPose(qf);
    const IkResult r = ik->solve(target, q_full, home);
    if (r.success) {
      ++success;
      double pe = 0.0, re = 0.0;
      ik->poseError(target, q_full, r.q, pe, re);
      EXPECT_LT(pe, ik->options().position_tolerance);
      EXPECT_LT(re, ik->options().rotation_tolerance);
      EXPECT_TRUE((r.q.array() >= lo.array() - 1e-9).all() && (r.q.array() <= hi.array() + 1e-9).all());
    }
  }
  EXPECT_GE(success, trials * 9 / 10);
}

TEST_F(IkTest, TaskPosesAreReachable) {
  // Default scene: bun on the table, toaster in front of the robot.
  BunDetection bun;
  bun.diameter = cfg.scene.bun_diameter;
  bun.height = cfg.scene.bun_height;
  bun.table_z = cfg.scene.table_height;
  bun.center = Eigen::Vector3d(cfg.scene.bun_xy.x(), cfg.scene.bun_xy.y(), bun.table_z + 0.5 * bun.height);
  const GraspPlanner planner(cfg.task, cfg.gripper, cfg.toaster);
  const auto grasp = planner.planGrasp(bun);
  const auto place = planner.planPlace(bun);
  ASSERT_TRUE(grasp && place);
  Vector7 ref = home;
  for (const Pose* p : {&grasp->via, &grasp->pregrasp, &grasp->grasp, &grasp->lift, &place->preplace, &place->place,
                        &place->lowered, &place->retreat, &place->retreat_up}) {
    const IkResult r = ik->solve(*p, q_full, ref);
    ASSERT_TRUE(r.success) << "target " << p->translation().transpose();
    ref = r.q;
  }
}

TEST_F(IkTest, UnreachablePoseFails) {
  const Pose far = makePose({2.0, 0.0, 1.0}, Eigen::Quaterniond::Identity());
  const IkResult r = ik->solve(far, q_full, home);
  EXPECT_FALSE(r.success);
  EXPECT_GT(r.position_error, 0.5);
}

TEST_F(IkTest, SolveFromConvergesTightlyWithoutNullspace) {
  Eigen::VectorXd qf = q_full;
  Vector7 q = home;
  q[0] += 0.05;
  q[3] -= 0.05;
  model->setArm(qf, q);
  const Pose target = model->tcpPose(qf);
  const IkResult r = ik->solveFrom(target, q_full, home, 200, nullptr, 1e-6, 1e-5, false);
  EXPECT_TRUE(r.success);
  EXPECT_LT(r.position_error, 1e-6);
}

TEST_F(IkTest, NullspaceStepKeepsTcpPose) {
  // Self-motion towards a preferred posture (upper-arm rotation differs) must not move the TCP.
  Vector7 preferred = home;
  preferred[2] += 0.5;
  const Vector7 step = ik->nullspaceStep(q_full, home, preferred, 0.01);
  EXPECT_GT(step.norm(), 1e-4);
  EXPECT_LE(step.cwiseAbs().maxCoeff(), 0.01 + 1e-12);
  EXPECT_GT(step.dot(preferred - home), 0.0);  // moves towards the preferred posture
  Eigen::VectorXd a = q_full, b = q_full;
  model->setArm(a, home);
  model->setArm(b, home + step);
  EXPECT_LT((model->tcpPose(a).translation() - model->tcpPose(b).translation()).norm(), 1e-4);
  // Near a joint limit the step never pushes further into the limit.
  Vector7 q = home;
  q[0] = ik->lowerBound()[0] + 0.05;
  const Vector7 s2 = ik->nullspaceStep(q_full, q, q, 0.01);
  EXPECT_GE(s2[0], -1e-9);
}

}  // namespace
