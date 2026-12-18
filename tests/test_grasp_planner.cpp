#include "g2/core/geometry.hpp"
#include "g2/perception/grasp_planner.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

using namespace g2;

namespace {

BunDetection makeBun(const AppConfig& cfg, double x, double y) {
  BunDetection b;
  b.diameter = cfg.scene.bun_diameter;
  b.height = cfg.scene.bun_height;
  b.table_z = cfg.scene.table_height;
  b.center = Eigen::Vector3d(x, y, b.table_z + 0.5 * b.height);
  return b;
}

}  // namespace

TEST(GraspPlanner, SideGraspGeometry) {
  const AppConfig cfg = test::loadDefaultConfig();
  const GraspPlanner planner(cfg.task, cfg.gripper, cfg.toaster);
  const BunDetection bun = makeBun(cfg, 0.55, 0.30);
  std::string err;
  const auto plan = planner.planGrasp(bun, &err);
  ASSERT_TRUE(plan) << err;
  // TCP on the bun axis, at least min_tcp_height above the table.
  EXPECT_NEAR(plan->grasp.translation().x(), 0.55, 1e-12);
  EXPECT_NEAR(plan->grasp.translation().y(), 0.30, 1e-12);
  EXPECT_NEAR(plan->grasp.translation().z() - bun.table_z, cfg.task.min_tcp_height, 1e-12);
  EXPECT_NEAR(plan->tcp_height, cfg.task.min_tcp_height, 1e-12);
  // Approach tilted down by approach_pitch, fingers closing horizontally.
  const Eigen::Matrix3d r = plan->grasp.linear();
  EXPECT_NEAR(std::asin(-r(2, 2)), cfg.task.approach_pitch, 1e-9);
  EXPECT_NEAR(r(2, 0), 0.0, 1e-12);
  // Pre-grasp is behind the grasp along the approach.
  const Eigen::Vector3d back = plan->grasp.translation() - plan->pregrasp.translation();
  EXPECT_NEAR(back.norm(), cfg.task.pregrasp_distance, 1e-9);
  EXPECT_GT(back.normalized().dot(r.col(2)), 0.999);
  EXPECT_NEAR(plan->lift.translation().z() - plan->grasp.translation().z(), cfg.task.lift_height, 1e-12);
  // Gripper widths.
  EXPECT_NEAR(plan->open_width, bun.diameter + cfg.gripper.opening_margin, 1e-12);
  EXPECT_NEAR(plan->close_width, bun.diameter - cfg.gripper.squeeze, 1e-12);
}

TEST(GraspPlanner, YawIsClamped) {
  const AppConfig cfg = test::loadDefaultConfig();
  const GraspPlanner planner(cfg.task, cfg.gripper, cfg.toaster);
  const double yaw = planner.yawFor(makeBun(cfg, 0.30, 0.90));
  EXPECT_NEAR(yaw, cfg.task.approach_yaw_limit, 1e-12);
}

TEST(GraspPlanner, PlaceInsideTheToaster) {
  const AppConfig cfg = test::loadDefaultConfig();
  const GraspPlanner planner(cfg.task, cfg.gripper, cfg.toaster);
  const BunDetection bun = makeBun(cfg, 0.55, 0.30);
  std::string err;
  const auto place = planner.planPlace(bun, &err);
  ASSERT_TRUE(place) << err;
  // Toaster faces the robot: insertion along +x.
  EXPECT_NEAR(place->insert_direction.x(), 1.0, 1e-9);
  const double rack = cfg.toaster.base_center.z() + cfg.toaster.cavity_floor_height + cfg.toaster.rack_height;
  EXPECT_NEAR(place->rack_z, rack, 1e-12);
  EXPECT_NEAR(planner.rackHeight(), rack, 1e-12);
  // Place TCP beyond the opening by place_depth, laterally centred in the cavity.
  const double front_x = cfg.toaster.base_center.x() - 0.5 * cfg.toaster.body_size.x();
  EXPECT_NEAR(place->place.translation().x(), front_x + cfg.task.place_depth, 1e-9);
  EXPECT_NEAR(place->place.translation().y(), -cfg.toaster.cavity_lateral_offset, 1e-9);
  // Level hand while inserting.
  EXPECT_NEAR(place->place.linear()(2, 2), -std::sin(cfg.task.place_pitch), 1e-9);
  // Pre-place is outside the toaster, retreat ends outside.
  EXPECT_LT(place->preplace.translation().x(), front_x);
  EXPECT_LT(place->retreat.translation().x(), front_x);
  EXPECT_GT(place->retreat_up.translation().z(), place->retreat.translation().z());
  // Lowering goes just below the release height (contact with the rack).
  EXPECT_NEAR(place->place.translation().z() - place->lowered.translation().z(), cfg.task.place_clearance + 0.002,
              1e-12);
  EXPECT_TRUE(planner.insideCavity(Eigen::Vector3d(place->place.translation().x(), place->place.translation().y(),
                                                   rack + 0.03)));
}

TEST(GraspPlanner, RejectsBunsThatDoNotFit) {
  const AppConfig cfg = test::loadDefaultConfig();
  const GraspPlanner planner(cfg.task, cfg.gripper, cfg.toaster);
  BunDetection wide = makeBun(cfg, 0.55, 0.30);
  wide.diameter = 0.10;  // wider than the OmniPicker opening
  std::string err;
  EXPECT_FALSE(planner.planGrasp(wide, &err));
  EXPECT_FALSE(err.empty());
  BunDetection tall = makeBun(cfg, 0.55, 0.30);
  tall.height = 0.085;  // does not fit under the toaster heater
  EXPECT_FALSE(planner.planPlace(tall, &err));
  BunDetection flat = makeBun(cfg, 0.55, 0.30);
  flat.height = 0.03;  // fingers would hit the table
  EXPECT_FALSE(planner.planGrasp(flat, &err));
  EXPECT_FALSE(graspTcpHeight(cfg.task, 0.03).has_value());
  EXPECT_TRUE(graspTcpHeight(cfg.task, 0.06).has_value());
}

TEST(GraspPlanner, FlippedPoseKeepsApproach) {
  const Pose p = makePose({0.1, 0.2, 0.3}, Eigen::Quaterniond(sideGraspRotation(0.2, 0.1)));
  const Pose f = GraspPlanner::flipped(p);
  EXPECT_TRUE(f.translation().isApprox(p.translation()));
  EXPECT_TRUE(f.linear().col(2).isApprox(p.linear().col(2), 1e-12));
  EXPECT_TRUE(f.linear().col(0).isApprox(-p.linear().col(0), 1e-12));
}
