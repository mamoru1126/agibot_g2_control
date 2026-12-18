// Self-collision geometry: convex hull distances, sphere covers and the G2 model file.
#include "g2/core/self_collision.hpp"

#include "g2/core/robot_model.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <random>

using namespace g2;

TEST(ConvexHull, BoxSignedDistance) {
  const ConvexHull box = boxHull(Pose::Identity(), Eigen::Vector3d(2.0, 2.0, 2.0));  // [-1, 1]^3
  EXPECT_NEAR(box.signedDistance(Eigen::Vector3d::Zero()), -1.0, 1e-12);
  EXPECT_NEAR(box.signedDistance(Eigen::Vector3d(0.5, 0.0, 0.0)), -0.5, 1e-12);
  EXPECT_NEAR(box.signedDistance(Eigen::Vector3d(3.0, 0.0, 0.0)), 2.0, 1e-12);
  // Outside a corner the exact distance is larger than any facet-plane distance.
  EXPECT_NEAR(box.signedDistance(Eigen::Vector3d(2.0, 2.0, 2.0)), std::sqrt(3.0), 1e-12);
  // With exact_below the value may be the (smaller) plane bound, never more than the distance.
  EXPECT_LE(box.signedDistance(Eigen::Vector3d(2.0, 2.0, 2.0), 0.5), std::sqrt(3.0) + 1e-12);
  EXPECT_TRUE(box.contains(Eigen::Vector3d(0.99, -0.99, 0.0)));
  EXPECT_FALSE(box.contains(Eigen::Vector3d(1.01, 0.0, 0.0)));
}

TEST(ConvexHull, RejectsNonConvexSurfaces) {
  // A box with one corner pushed inwards is not convex.
  std::vector<Eigen::Vector3d> v;
  for (int i = 0; i < 8; ++i) v.emplace_back(i & 1 ? 1.0 : -1.0, i & 2 ? 1.0 : -1.0, i & 4 ? 1.0 : -1.0);
  v[7] = Eigen::Vector3d(0.2, 0.2, 0.2);
  const std::vector<std::array<int, 3>> t = {{0, 1, 3}, {0, 3, 2}, {4, 6, 7}, {4, 7, 5}, {0, 4, 5}, {0, 5, 1},
                                             {2, 3, 7}, {2, 7, 6}, {0, 2, 6}, {0, 6, 4}, {1, 5, 7}, {1, 7, 3}};
  EXPECT_THROW(ConvexHull(v, t), std::runtime_error);
}

TEST(ConvexHull, CoverBoxContainsTheBox) {
  Pose pose = makePose(Eigen::Vector3d(0.1, -0.2, 0.3),
                       Eigen::Quaterniond(Eigen::AngleAxisd(0.4, Eigen::Vector3d(1, 2, 3).normalized())));
  const Eigen::Vector3d size(0.13, 0.062, 0.099);
  const auto spheres = coverBox(pose, size, 0.025);
  ASSERT_FALSE(spheres.empty());
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> u(-0.5, 0.5);
  for (int k = 0; k < 2000; ++k) {
    const Eigen::Vector3d p = pose * Eigen::Vector3d(u(rng) * size.x(), u(rng) * size.y(), u(rng) * size.z());
    const bool covered = std::any_of(spheres.begin(), spheres.end(), [&](const CollisionSphere& s) {
      return (p - s.center).norm() <= s.radius + 1e-12;
    });
    ASSERT_TRUE(covered) << p.transpose();
  }
}

TEST(SelfCollisionModel, LoadsTheG2Geometry) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const SelfCollisionModel self(cfg.robot.collision_model_path, model);
  const auto names = self.bodyNames();
  for (const char* n : {"body_link5", "body_link4", "head_link3", "arm_l_link5", "arm_r_link5", "gripper_r_base_link"}) {
    EXPECT_NE(std::find(names.begin(), names.end(), n), names.end()) << n;
  }
  EXPECT_GT(self.spherePadding(), 0.0);
  EXPECT_GT(self.hullPadding(), 0.0);
  // Links that touch by design are not checked; the forearm against the torso is.
  const auto pairs = self.checkedPairs();
  const auto has = [&](const std::string& a, const std::string& b) {
    return std::any_of(pairs.begin(), pairs.end(), [&](const auto& p) {
      return (p.first == a && p.second == b) || (p.first == b && p.second == a);
    });
  };
  EXPECT_FALSE(has("arm_l_link1", "body_link5"));
  EXPECT_FALSE(has("arm_l_link4", "arm_l_link5"));
  EXPECT_TRUE(has("arm_l_link5", "body_link5"));
  EXPECT_TRUE(has("arm_l_link6", "body_link4"));
  EXPECT_TRUE(has("arm_l_link7", "arm_r_link7"));
}

TEST(SelfCollisionModel, ContactPairsAreCheckedWithoutPadding) {
  // The upper arm stays within 12 mm of the torso hull, so its padded shapes always overlap; it is
  // a contact pair checked on the unpadded shapes instead of an allowed (unchecked) pair.
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  SelfCollisionModel self(cfg.robot.collision_model_path, model);
  const auto contact = self.contactPairs();
  ASSERT_EQ(contact.size(), 1u);
  EXPECT_EQ(contact[0].first, std::make_pair(std::string("arm_l_link2"), std::string("body_link5")));
  EXPECT_NEAR(contact[0].second, 0.003, 1e-12);

  const auto find = [&](const Eigen::VectorXd& q) {
    for (const auto& r : self.pairClearances(q)) {
      if (r.body_a == "arm_l_link2" && r.body_b == "body_link5") return r;
    }
    ADD_FAILURE() << "arm_l_link2 / body_link5 is not checked";
    return SelfCollisionResult{};
  };
  // Initial pose: 9.40 mm between the unpadded shapes (scripts/analyze_physx_self_collision.py
  // computes the same value from the URDF).
  Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  SelfCollisionResult r = find(q);
  EXPECT_TRUE(r.contact_pair);
  EXPECT_NEAR(r.shape_clearance * 1000.0, 9.40, 0.01);
  EXPECT_NEAR(r.clearance, r.shape_clearance, 1e-12);  // contact detection: plain shape clearance
  self.setPlanningMargin(0.01);
  r = find(q);
  EXPECT_NEAR(r.clearance, r.shape_clearance - 0.003 + 0.01, 1e-12);  // planner: required clearance

  // Pose that an earlier plan reached (bun offset -0.1, 0.1): the upper arm enters the torso hull
  // by 1.30 mm, which the allowed pair used to hide.
  Vector7 arm;
  arm << -0.311926, 1.61238, 1.39709, -2.0677, 1.25623, -0.0344951, 0.908338;
  model.setArm(q, arm);
  r = find(q);
  EXPECT_NEAR(r.shape_clearance * 1000.0, -1.30, 0.01);
  const SelfCollisionResult worst = self.check(q);
  EXPECT_LT(worst.clearance, 0.01);
  EXPECT_EQ(worst.body_a, "arm_l_link2");
  EXPECT_EQ(worst.body_b, "body_link5");
}

TEST(SelfCollisionModel, RejectsAPairThatIsBothAllowedAndAContactPair) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  const std::string path = ::testing::TempDir() + "g2_contact_pair_conflict.yaml";
  {
    std::ofstream f(path);
    f << "moving_links: [arm_l_link1]\n"
         "links:\n"
         "  arm_l_link1: {spheres: [[0, 0, 0, 0.05]]}\n"
         "  body_link5: {spheres: [[0, 0, 0, 0.1]]}\n"
         "allowed_pairs:\n"
         "  - [arm_l_link1, body_link5]\n"
         "contact_pairs:\n"
         "  - {links: [body_link5, arm_l_link1], clearance: 0.0}\n";
  }
  EXPECT_THROW(SelfCollisionModel(path, model), std::runtime_error);
}

TEST(SelfCollisionModel, InitialPoseIsClearAndAttachedBodiesAreChecked) {
  const AppConfig cfg = test::loadDefaultConfig();
  RobotModel model(test::modelOptions(cfg));
  SelfCollisionModel self(cfg.robot.collision_model_path, model);
  self.setPlanningMargin(cfg.robot.self_collision_margin);
  const Eigen::VectorXd q = test::initialConfiguration(model, cfg);
  const SelfCollisionResult home = self.check(q);
  EXPECT_GT(home.clearance, cfg.robot.self_collision_margin) << home.body_a << " / " << home.body_b;

  // A sphere attached to the TCP that sits inside the torso must be reported.
  const Pose tcp = model.tcpPose(q);
  const Pose torso = model.framePose(q, "body_link5");
  const Eigen::Vector3d inside_torso = tcp.inverse() * (torso * Eigen::Vector3d(0.0, 0.0, 0.25));
  self.attach("probe", model.tcpFrame(), {{inside_torso, 0.01}}, 0.0);
  const SelfCollisionResult hit = self.check(q);
  EXPECT_LT(hit.clearance, 0.0);
  EXPECT_EQ(hit.body_a, "probe");
  self.detach("probe");
  EXPECT_NEAR(self.check(q).clearance, home.clearance, 1e-12);
}
