#include "g2/core/config.hpp"

#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>

using namespace g2;

TEST(Config, LoadsDefaultConfiguration) {
  const AppConfig cfg = test::loadDefaultConfig();
  EXPECT_TRUE(std::filesystem::exists(cfg.robot.urdf_path)) << cfg.robot.urdf_path;
  EXPECT_EQ(cfg.robot.tcp_frame, "gripper_l_center_link");
  EXPECT_DOUBLE_EQ(cfg.robot.servo_rate_hz, 100.0);
  EXPECT_GT(cfg.robot.servo_control_period, 1.0 / cfg.robot.servo_rate_hz);
  EXPECT_EQ(cfg.head_camera.parent_frame, "head_link3");
  EXPECT_EQ(cfg.hand_camera.parent_frame, "arm_l_end_link");
  EXPECT_EQ(cfg.head_camera.width, 640);
  EXPECT_EQ(cfg.head_camera.height, 400);
  EXPECT_NEAR(cfg.head_camera.rotation.norm(), 1.0, 1e-9);
  EXPECT_EQ(cfg.gripper.opening_table.size(), 12u);
  EXPECT_NEAR(cfg.toaster.cavity_size.z(), 0.095, 1e-12);
  EXPECT_NEAR(cfg.toaster.yaw, M_PI, 1e-9);
  EXPECT_EQ(cfg.scene.initial_joints.count("idx13_head_joint3"), 1u);
  EXPECT_NEAR(cfg.robot.tcp_offset.translation().z(), 0.13008, 1e-12);
}

TEST(Config, ImpedanceGainsWithinGdkRange) {
  const AppConfig cfg = test::loadDefaultConfig();
  const Vector7 lo = (Vector7() << 50, 50, 50, 60, 30, 30, 30).finished();
  const Vector7 hi = (Vector7() << 500, 500, 500, 600, 300, 300, 300).finished();
  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_GE(cfg.robot.impedance_kp[i], lo[i]);
    EXPECT_LE(cfg.robot.impedance_kp[i], hi[i]);
  }
}

TEST(Config, MissingFileThrows) { EXPECT_THROW(loadConfig("/nonexistent/config.yaml"), std::runtime_error); }

TEST(Config, RelativeUrdfIsResolvedAgainstConfigDirectory) {
  const std::string dir = std::filesystem::temp_directory_path().string() + "/g2_config_test";
  std::filesystem::create_directories(dir);
  const std::string path = dir + "/c.yaml";
  {
    std::ofstream f(path);
    f << "robot:\n  urdf: models/robot.urdf\n  collision_model: models/collision.yaml\n"
      << "  impedance_kp: [100, 100, 100, 100, 50, 50, 50]\n"
      << "task:\n  place_depth: 0.03\n";
  }
  const AppConfig cfg = loadConfig(path);
  EXPECT_EQ(cfg.robot.urdf_path, dir + "/models/robot.urdf");
  EXPECT_EQ(cfg.robot.collision_model_path, dir + "/models/collision.yaml");
  EXPECT_DOUBLE_EQ(cfg.robot.impedance_kp[0], 100.0);
  EXPECT_DOUBLE_EQ(cfg.task.place_depth, 0.03);
  std::filesystem::remove_all(dir);
}

TEST(Config, WrongVectorSizeThrows) {
  const std::string path = std::filesystem::temp_directory_path().string() + "/g2_bad_config.yaml";
  {
    std::ofstream f(path);
    f << "robot:\n  urdf: x.urdf\n  collision_model: c.yaml\n  impedance_kp: [1, 2, 3]\n";
  }
  EXPECT_THROW(loadConfig(path), std::runtime_error);
  std::remove(path.c_str());
}

TEST(Config, CollisionModelIsRequired) {
  // Without the self-collision geometry the planner could not keep the arm away from the body.
  const std::string path = std::filesystem::temp_directory_path().string() + "/g2_no_collision.yaml";
  {
    std::ofstream f(path);
    f << "robot:\n  urdf: x.urdf\n";
  }
  EXPECT_THROW(loadConfig(path), std::runtime_error);
  std::filesystem::remove(path);
}
